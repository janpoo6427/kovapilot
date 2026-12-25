"""Advance only the test loop's clock. The two-phone HTTP test still waits in real time."""
import asyncio


async def expire_teardown(state, monkeypatch):
  loop = asyncio.get_running_loop()
  clock = loop.time
  timer = state.teardown
  assert timer is not None and not timer.cancelled()
  # Run the real teardown before the sentinel, including the reconnect check.
  done = loop.create_future()
  loop.call_at(timer.when() + 0.1, done.set_result, None)
  with monkeypatch.context() as patch:
    patch.setattr(loop, "time", lambda: clock() + 5.1)
    await asyncio.wait_for(done, 0.5)
