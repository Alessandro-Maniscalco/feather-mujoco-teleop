"""Body-control dispatch capability; motion authority remains in the runtime."""
BODY_CONTROL_API = "teleop-body-v1"


def is_body_runtime(runtime):
    marker = getattr(runtime, "body_control_api", None)
    if marker is not None:
        if type(marker) is not str or marker != BODY_CONTROL_API:
            raise ValueError("unsupported_body_control_api")
        return True
    # Preserve existing owners without importing their implementation for the
    # standalone controller. The marker only selects the body wire interface.
    from .body_runtime import BodyRuntime
    return isinstance(runtime, BodyRuntime)
