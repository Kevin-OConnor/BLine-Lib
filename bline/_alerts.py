"""Where the Python line's diagnostics go: ``wpiutil.Alert``.

The Python line of ``bline/Alerts.cpp``, and it follows the same rules. Each of
the library's diagnostics is a *condition* rather than an event, so each gets one
alert, created on first occurrence and kept; repeating a diagnostic updates the
text rather than piling up duplicates. Nothing here raises, which is what lets
the same mechanism serve the tracking loop.

This registry is separate from the one inside the extension module -- the C++
half raises its own alerts from ``Path`` and ``JsonUtils`` -- so
``bline.clear_alerts()`` clears both. See ``bline/__init__.py``.
"""

import threading

import wpiutil

__all__ = ["ALERT_GROUP", "Level", "raise_alert", "clear_alerts"]

#: The Alert group every BLine diagnostic is published under, matching
#: ``bline::kAlertGroup``. Dashboards group by this, so BLine's diagnostics stay
#: separate from the robot program's own.
ALERT_GROUP = "BLine"

#: Re-exported so callers do not have to reach into wpiutil for the enum.
Level = wpiutil.Alert.Level

_lock = threading.RLock()

#: The alerts this module has raised, keyed by id. Keyed rather than created per
#: occurrence because the backend rejects a second alert with the same group and
#: id, and because repeating a diagnostic should refresh one dashboard entry.
_alerts: "dict[str, wpiutil.Alert]" = {}


def raise_alert(alert_id: str, level, text: str) -> None:
    """Raise one of the library's alerts.

    :param alert_id: Stable identifier for the condition, unique within the
        group. This is what decides whether a diagnostic updates an existing
        alert or creates a new one, so it must not vary with the details of a
        particular occurrence -- those belong in ``text``.
    :param level: Urgency. HIGH for something that stops the path being followed
        at all; MEDIUM for something the library worked around.
    :param text: The message shown on the dashboard.
    """
    try:
        with _lock:
            alert = _alerts.get(alert_id)
            if alert is None:
                _alerts[alert_id] = alert = wpiutil.Alert(
                    ALERT_GROUP, alert_id, text, level
                )
            else:
                # Same condition, new details.
                alert.set_text(text)
            alert.set(True)
    except Exception:  # noqa: BLE001 - a diagnostic must never become a fault
        # The C++ line guarantees RaiseAlert does not throw, and the tracking
        # loop depends on that. Reaching wpiutil can fail in a bare interpreter
        # with no HAL, which is exactly where a raised diagnostic matters least.
        pass


def clear_alerts() -> None:
    """Clear every alert this module has raised.

    Alerts persist once raised, which is what you want for a path that failed
    validation at startup. A program that rebuilds its paths between routines --
    or a test that wants to see only what the code under test reported -- can
    call this to drop the previous set.
    """
    with _lock:
        for alert in _alerts.values():
            try:
                alert.close()
            except Exception:  # noqa: BLE001
                pass
        _alerts.clear()
