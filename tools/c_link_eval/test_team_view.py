import asyncio as aio
import json

from team_view import TeamView, encode


def test_team():
    aio.run(aio.wait_for(run(), 5))


async def run():
    received = aio.Queue()

    async def mission(r, w):
        w.write(encode(dict(type='hello', env='gazebo')))
        w.write(encode(dict(type='state', seq=1)))
        while line := await r.readline():
            await received.put(line)
            w.write(encode(dict(type='c_reply')))
            w.write(encode(dict(type='holds', items=[])))
        w.close()
        await received.put(None)

    async with await aio.start_server(mission, '127.0.0.1', 0) as server:
        # The two test listeners represent identities already verified by the caller.
        def trusted(w):
            return w.get_extra_info('sockname') == control.sockets[0].getsockname()

        hub = TeamView(server.sockets[0].getsockname()[1], may_control=trusted)
        async with await aio.start_server(hub.serve, '127.0.0.1', 0) as proxy, \
                await aio.start_server(hub.serve, '127.0.0.1', 0) as control:
            clients = []
            for i in range(7):
                r, w = await aio.open_connection(*(proxy if i else control).sockets[0].getsockname())
                clients.append((r, w))
                assert json.loads(await r.readline())['access'] == ('read_only' if i else 'control')
                assert json.loads(await r.readline())['seq'] == 1
            w.write(encode(dict(type='ping')))
            w.write(encode(dict(type='request', request_id='blocked')))
            err = json.loads(await r.readline())
            assert err['code'] == 'read_only' and err['request_id'] == 'blocked'
            ping = encode(dict(type='ping'))
            clients[0][1].write(ping)
            assert await received.get() == ping
            assert json.loads(await clients[0][0].readline())['type'] == 'c_reply'
            for r, _ in clients:
                assert json.loads(await r.readline())['type'] == 'holds'
            clients[0][1].close()
            assert await received.get() is None
            # A viewer reconnects before the operator. Neither old nor new
            # viewers may control the mission, even when no operator is present.
            clients = clients[1:]
            clients.append(await aio.open_connection(*proxy.sockets[0].getsockname()))
            for r, w in clients:
                w.write(encode(dict(type='request', request_id='blocked')))
                assert json.loads(await r.readline())['code'] == 'read_only'
            assert received.empty()
            clients.append(await aio.open_connection(*control.sockets[0].getsockname()))
            for r, w in clients:
                role = 'control' if w is clients[-1][1] else 'read_only'
                assert json.loads(await r.readline())['access'] == role
                assert json.loads(await r.readline())['seq'] == 1
                w.close()
