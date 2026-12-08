"""Ordered, asynchronous trial recording for the SOL control process."""
import csv
from queue import Queue
from threading import Event, Thread

from .record import write_meta


class TrialCsv:
    # One producer and one outstanding trial. Reserve slots for finish and shutdown.
    MAX_PENDING_ROWS = 4096

    def __init__(self, events):
        self.events = events
        self.queue = Queue(self.MAX_PENDING_ROWS + 3)
        self.ready = Event()
        self.ready.set()
        self.error = ''
        self.thread = Thread(target=self._write, name='SOL CSV')
        self.thread.start()

    def start(self, folder, meta):
        self.error = ''
        self.ready.clear()
        self.queue.put_nowait(('start', (folder, meta)))

    def sample(self, row):
        if self.queue.qsize() >= self.MAX_PENDING_ROWS:
            return False
        self.queue.put_nowait(('row', row))
        return True

    def finish(self, reason):
        self.queue.put_nowait(('finish', reason))

    def close(self):
        self.queue.put_nowait(('close', None))
        self.thread.join()

    def _write(self):
        stream = None
        while True:
            action, value = self.queue.get()
            if action == 'close':
                return
            try:
                if action == 'start':
                    folder, meta = value
                    folder.mkdir(parents=True)
                    write_meta(folder, meta)
                    stream = (folder / '跟踪.csv').open('x', newline='', encoding='utf-8-sig')
                    writer = csv.writer(stream)
                    writer.writerow(['时间(s)', '目标角度(°)', '实测角度(°)', '目标拉力(N)',
                                     '实测拉力(N)', '传感器原值', '指令速度(rad/s)', '电机CAN ID',
                                     '拉力通道', '跟踪模式', 'Kp', 'Ki', 'Kd', '速度前馈(rad/s)'])
                elif action == 'row' and not self.error:
                    writer.writerow(value)
                elif action == 'finish':
                    if stream is not None:
                        stream.close()
                        meta['结果'] = value if not self.error or self.error == value else f'{value} · {self.error}'
                        write_meta(folder, meta)
            except Exception as exc:
                self.error = f'CSV 保存失败：{exc}'
            if action == 'finish':
                stream = None
                self.events.put(('record', self.error or f'已保存 {folder.name}/跟踪.csv'))
                self.ready.set()
