"""RC10 adapter over the Apple AMP perception pin. The Apple tree is not vendored here."""

APPLE_PIN = "d887c5f2accb258a633cd6d3db308adc677a7a27"


def __getattr__(name):
    if name == "SpatialPerception":
        from .session import SpatialPerception
        return SpatialPerception
    if name == "ensure_apple":
        from .runtime import ensure_apple
        return ensure_apple
    raise AttributeError(name)
