"""Async conversation lifecycle without ROS, hardware, or inference imports."""

import asyncio


async def run_session(
    run,
    *,
    stop_event,
    activity,
    idle_timeout_seconds,
    max_session_seconds,
    heartbeat,
    logger,
    poll_interval=1.0,
    on_stop_requested=None,
):
    """Supervise a session and join every task before handing audio back to wake detection."""

    async def idle_watch():
        while not stop_event.is_set():
            await asyncio.sleep(poll_interval)
            if idle_timeout_seconds > 0 and activity.idle_seconds() >= idle_timeout_seconds:
                stop_event.set()
                return "idle timeout"
        return "stop requested"

    run_task = asyncio.create_task(run)
    stop_task = asyncio.create_task(asyncio.to_thread(stop_event.wait))
    idle_task = asyncio.create_task(idle_watch())
    heartbeat_task = asyncio.create_task(heartbeat)
    max_task = asyncio.create_task(asyncio.sleep(max_session_seconds))
    tasks = {run_task, stop_task, idle_task, heartbeat_task, max_task}
    reason = None
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        if run_task in done and not run_task.cancelled():
            exc = run_task.exception()
            if exc is not None:
                logger.error(f"Voice agent task failed: {type(exc).__name__}: {exc}")
        reason = "session ended"
        if max_task in done:
            reason = "max session duration"
        elif idle_task in done:
            try:
                reason = idle_task.result()
            except Exception:
                reason = "idle watcher ended"
        elif stop_event.is_set():
            reason = "stop requested"
        elif run_task in done:
            reason = "agent run completed"
        logger.info(f"Stopping voice session: {reason}")
        return reason
    finally:
        stop_event.set()
        for task in tasks:
            if not task.done():
                task.cancel()
        if reason == "stop requested" and on_stop_requested is not None:
            tasks.add(asyncio.create_task(on_stop_requested(run_task)))
        results = await asyncio.gather(*tasks, return_exceptions=True)
        for result in results:
            if isinstance(result, Exception):
                logger.debug(f"Session task cleanup: {type(result).__name__}: {result}")
