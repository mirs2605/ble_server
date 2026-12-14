"""予約JSONとROS 2予約サービスを変換し、結果をBLEの小さなページに分割する。"""

import asyncio
from collections import OrderedDict
import json
import re
import struct
import time

from mirs_msgs.srv import ManageCleaningSchedule

from .converter import JsonPolygonConverter


_OPERATIONS = {'schedule_pull': ManageCleaningSchedule.Request.GET,
               'schedule_upsert': ManageCleaningSchedule.Request.SET}
_REQUEST_ID = re.compile(r'[0-9a-f]{16}')
_PAGE_REQUEST = re.compile(rb'@([0-9a-f]{16}):([0-9a-f]{4})')
_PAGE_BYTES = 18  # 識別子1 byteと位置2 bytesを加えて21 bytes


def schedule_message(frame):
    """予約操作のJSONを返す。別のミッション種別や不正なJSONにはNoneを返す。"""
    try:
        message = json.loads(frame)
    except (UnicodeError, ValueError, RecursionError):
        return None
    if isinstance(message, dict) and isinstance(message.get('type'), str) and message['type'] in _OPERATIONS:
        return message
    return None


class ScheduleProtocol:
    """端末ごとに1件の予約応答を最大60 s保持する。"""

    def __init__(self, client, max_coord_abs):
        """ROS予約クライアントと座標上限 [m] を設定する。"""
        self._client = client
        self._zone = JsonPolygonConverter(max_coord_abs_val=max_coord_abs)
        self._results = OrderedDict()

    def page(self, frame, peer):
        """ページ要求ならBLE応答を返す。JSONなど別形式の要求にはNoneを返す。"""
        page = _PAGE_REQUEST.fullmatch(frame)
        if not page:
            return None
        request_id, offset = page.groups()
        offset = int(offset, 16)
        entry = self._results.get(peer)
        if entry is None or entry[0] != request_id.decode() or time.monotonic() >= entry[1]:
            return b'NACK'
        payload = entry[2]
        if payload is None:
            return b'WAIT'
        if offset >= len(payload):
            return b'NACK'
        return b'P' + struct.pack('>H', offset) + payload[offset:offset + _PAGE_BYTES]

    def submit(self, message, peer) -> bytes:
        """予約操作を非同期で依頼し、受付状態を返す。応答はページ要求で取得する。"""
        request_id = message.get('request_id')
        if not isinstance(request_id, str) or not _REQUEST_ID.fullmatch(request_id):
            return b'NACK'
        entry = self._results.get(peer)
        if entry and time.monotonic() < entry[1]:
            if entry[0] == request_id:
                return b'READ'
            if entry[2] is None:
                return b'BUSY'
        self._results[peer] = (request_id, time.monotonic() + 60.0, None)
        self._results.move_to_end(peer)
        if len(self._results) > 16:
            self._results.popitem(last=False)
        try:
            request = self._to_ros(message)
        except (ValueError, TypeError, OverflowError):
            self._complete(peer, request_id, {'status': 'invalid'})
            return b'READ'
        if not self._client.service_is_ready():
            self._complete(peer, request_id, {'status': 'unavailable'})
            return b'READ'

        # ROS executorの結果をD-Busスレッドへ戻してから、端末別の応答を更新する。
        loop = asyncio.get_running_loop()
        try:
            self._client.call_async(request).add_done_callback(
                lambda future: loop.call_soon_threadsafe(self._on_result, peer, request_id, request.index, future))
        except Exception:
            self._complete(peer, request_id, {'status': 'unavailable'})
        return b'READ'

    def _to_ros(self, message):
        req = ManageCleaningSchedule.Request
        operation = _OPERATIONS[message['type']]
        request = req(operation=operation)
        if operation == req.GET:
            index = message.get('index')
            if type(index) is not int or not 0 <= index < 32:
                raise ValueError('invalid index')
            request.index = index
            return request
        key = message.get('id')
        expected = message.get('expected_revision')
        revision = message.get('revision')
        deleted = message.get('deleted')
        if (not isinstance(key, str) or not 1 <= len(key) <= 64 or '\x00' in key
                or type(expected) is not int or type(revision) is not int
                or not 0 <= expected < revision < 2**63 or type(deleted) is not bool):
            raise ValueError('invalid id or revision')
        request.schedule.id = key
        request.expected_revision = expected
        request.new_revision = revision
        if deleted:
            request.operation = req.DELETE
        else:
            if type(message.get('enabled')) is not bool or message.get('frame_id') != 'map':
                raise ValueError('invalid schedule state')
            request.schedule.enabled = message['enabled']
            start = message.get('time')
            days = message.get('weekdays')
            zone = ''
            map_revision = message.get('map_revision')
            polygon = message.get('polygon')
            if (not isinstance(start, str) or not re.fullmatch(r'(?:[01][0-9]|2[0-3]):[0-5][0-9]', start)
                    or not isinstance(days, list) or not 1 <= len(days) <= 7
                    or any(type(day) is not int or not 1 <= day <= 7 for day in days)
                    or not isinstance(zone, str) or len(zone) > 80
                    or not isinstance(map_revision, str) or not re.fullmatch(r'[0-9a-f]{64}', map_revision)
                    or not isinstance(polygon, list) or not 3 <= len(polygon) <= 65):
                raise ValueError('invalid schedule')
            if days != sorted(set(days)) or polygon[0] != polygon[-1]:
                raise ValueError('invalid weekdays or open polygon')
            result = self._zone.convert(message)
            if result is None:
                raise ValueError('invalid polygon')
            request.schedule.hour, request.schedule.minute = map(int, start.split(':'))
            request.schedule.weekdays = days
            request.schedule.timezone = zone
            request.schedule.map_revision = map_revision
            request.schedule.zone = result.message
        return request

    def _on_result(self, peer, request_id, index, future):
        try:
            response = future.result()
        except Exception:
            self._complete(peer, request_id, {'status': 'unavailable'})
            return
        res = ManageCleaningSchedule.Response
        codes = {res.OK: 'ok', res.CONFLICT: 'conflict', res.INVALID: 'invalid'}
        schedule = response.schedule
        data = {
            'status': codes.get(response.status, 'unavailable'),
            'count': response.count,
            'index': index,
            'map_revision': response.map_revision,
        }
        if schedule.id:
            item = {'id': schedule.id, 'revision': response.revision,
                    'deleted': not response.exists}
            data['item'] = item
            if response.exists:
                points = [{'x': round(p.x, 3), 'y': round(p.y, 3)}
                          for p in schedule.zone.polygon.points]
                item.update({
                    'enabled': schedule.enabled,
                    'time': f'{schedule.hour:02d}:{schedule.minute:02d}',
                    'weekdays': list(schedule.weekdays),
                    'map_revision': schedule.map_revision,
                    'frame_id': schedule.zone.header.frame_id,
                    'polygon': points + points[:1],
                    'timezone': schedule.timezone,
                    'next_run': response.next_run,
                    'upcoming_days': list(response.upcoming_days),
                    'last_result': response.last_result,
                })
        self._complete(peer, request_id, data)

    def _complete(self, peer, request_id, result):
        entry = self._results.get(peer)
        if entry and entry[0] == request_id:
            result['request_id'] = request_id
            payload = json.dumps(result, separators=(',', ':')).encode() + b'\n'
            self._results[peer] = (request_id, entry[1], payload)
