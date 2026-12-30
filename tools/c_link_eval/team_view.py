"""Share one Gazebo D link. The caller must identify authorized control connections."""
import asyncio as aio
import json
import time


class TeamView:
    def __init__(self, port, *, may_control):
        self.may_control = may_control
        self.port = port
        self.owner = None
        self.cache = {}
        self.viewers = set()

    async def serve(self, reader, writer):
        # Use only the caller's trusted transport identity, never client messages.
        owner = self.owner is None and self.may_control(writer) is True
        tasks = []
        upstream = None
        try:
            if owner:
                self.owner = writer
                src, upstream = await aio.wait_for(
                    aio.open_connection('127.0.0.1', self.port), 3)
                tasks = [aio.create_task(self._broadcast(src, writer)),
                         aio.create_task(self._receive(reader, writer, upstream))]
            else:
                if len(self.viewers) >= 32:
                    return
                self.viewers.add(writer)
                for line in self.cache.values():
                    writer.write(line)
                await self._receive(reader, writer, None)
                return
            await aio.wait(tasks, return_when=aio.FIRST_COMPLETED)
        except (OSError, ValueError, aio.TimeoutError):
            pass
        finally:
            if owner:
                self.owner = None
                self.cache.clear()
                # Close upstream so C detects loss. Keep viewers, without replaying
                # stale state or sending synthetic keepalives on behalf of D.
            self.viewers.discard(writer)
            writer.close()
            if upstream:
                upstream.close()
            for task in tasks:
                task.cancel()
            await aio.gather(*tasks, return_exceptions=True)

    async def _broadcast(self, src, writer):
        while line := await aio.wait_for(src.readline(), 6):
            msg = json.loads(line)
            kind = msg['type']
            if 'hello' not in self.cache:
                if kind != 'hello' or msg.get('env') != 'gazebo':
                    return
                line = encode(dict(msg, access='control'))
                self.cache[kind] = encode(dict(msg, access='read_only'))
            elif kind in ('state', 'holds'):
                self.cache[kind] = line
            if kind in ('hello', 'state', 'holds'):
                for view in tuple(self.viewers):
                    if view.is_closing() or view.transport.get_write_buffer_size() > 262144:
                        self.viewers.discard(view)
                        view.close()
                    else:
                        view.write(self.cache[kind])
            writer.write(line)
            await aio.wait_for(writer.drain(), 2)

    async def _receive(self, reader, writer, upstream):
        while line := await aio.wait_for(reader.readline(), 5):
            if not line.endswith(b'\n'):
                return
            if upstream is not None:
                upstream.write(line)
                await aio.wait_for(upstream.drain(), 2)
                continue
            msg = json.loads(line)
            if not isinstance(msg, dict):
                return
            if msg.get('type') == 'ping':
                continue
            writer.write(encode(dict(v=1, type='error', sent_ms=int(time.time()*1000),
                                     code='read_only', detail='Read-only connection',
                                     request_id=msg.get('request_id'))))
            await aio.wait_for(writer.drain(), 2)


def encode(msg):
    return (json.dumps(msg, separators=(',', ':')) + '\n').encode()
