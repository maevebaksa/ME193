"""Passive BLE/iBeacon discovery. No device is connected or commanded."""
import asyncio
import time
import uuid


def parse_ibeacon(data):
    if len(data) < 23 or data[:2] != b'\x02\x15':
        return None
    return {'uuid': str(uuid.UUID(bytes=data[2:18])),
            'major': int.from_bytes(data[18:20], 'big'),
            'minor': int.from_bytes(data[20:22], 'big'),
            'tx_power': int.from_bytes(data[22:23], 'big', signed=True)}


def parse_me134(data):
    if len(data) >= 5 and data[:4] == b'FIS\x01' and 1 <= data[4] <= 16:
        return {'protocol': 'ME134', 'beacon_id': data[4]}
    return None


class BeaconScanner:
    def __init__(self):
        self.mode = 'off'
        self.devices = {}
        self.error = None

    def detected(self, device, advertisement):
        beacon = parse_ibeacon(advertisement.manufacturer_data.get(0x004C, b''))
        self.devices[device.address] = {'address': device.address,
            'name': advertisement.local_name or device.name or 'Unknown',
            'rssi': advertisement.rssi, 'ibeacon': beacon,
            'me134': parse_me134(advertisement.manufacturer_data.get(0xFFFF, b'')),
            'seen_at': time.time()}

    def snapshot(self):
        now = time.time()
        return [dict(d, age_s=max(0, now-d['seen_at']),
                     id=(d.get('me134') or {}).get('beacon_id', d['address']))
                for d in self.devices.values() if now - d['seen_at'] < 15]

    async def run(self):
        scanner = None
        while True:
            try:
                if self.mode == 'scan' and scanner is None:
                    from bleak import BleakScanner
                    scanner = BleakScanner(self.detected)
                    await scanner.start()
                    self.error = None
                elif self.mode == 'off' and scanner is not None:
                    await scanner.stop()
                    scanner = None
                await asyncio.sleep(0.5)
            except asyncio.CancelledError:
                if scanner:
                    await scanner.stop()
                raise
            except Exception as exc:
                self.error = str(exc)
                scanner = None
                await asyncio.sleep(3)
