"""Weather SimVar reads shared by the real adapter and the fake sim.

``read_weather_vars()`` returns ``{SIMVAR NAME: float|None}``; None = unavailable.
MsfsSim uses :class:`WeatherVarsMixin` (needs ``read_var(name, unit)``); FakeSim uses
:class:`FakeWeatherMixin` (needs ``self._wx`` set in __init__).
"""
from __future__ import annotations

WEATHER_VARS = (
    ("AMBIENT WIND DIRECTION", "degrees"),       # degrees true, the direction the wind blows FROM
    ("AMBIENT WIND VELOCITY", "knots"),
    ("AMBIENT VISIBILITY", "meters"),
    ("AMBIENT PRECIP STATE", "mask"),            # 2 none, 4 rain, 8 snow
    ("AMBIENT TEMPERATURE", "celsius"),
    ("SEA LEVEL PRESSURE", "millibars"),
    ("AMBIENT PRESSURE", "millibars"),
    ("BAROMETER PRESSURE", "millibars"),
    ("AMBIENT IN CLOUD", "bool"),
)


class WeatherVarsMixin:
    def read_weather_vars(self) -> dict:
        out = {}
        for name, unit in WEATHER_VARS:
            try:
                out[name] = self.read_var(name, unit)
            except Exception:  # noqa: BLE001
                out[name] = None
        return out


class FakeWeatherMixin:
    """_wx = {"wind_kt", "wind_from", "turb_kt", optional "vis_m", "precip", "temp_c", "qnh"}"""

    def read_weather_vars(self) -> dict:
        w = getattr(self, "_wx", {})
        qnh = float(w.get("qnh", 1013.25))
        return {
            "AMBIENT WIND DIRECTION": float(w.get("wind_from", 0.0)),
            "AMBIENT WIND VELOCITY": float(w.get("wind_kt", 0.0)),
            "AMBIENT VISIBILITY": float(w.get("vis_m", 20000.0)),
            "AMBIENT PRECIP STATE": float(w.get("precip", 2)),
            "AMBIENT TEMPERATURE": float(w.get("temp_c", 15.0)),
            "SEA LEVEL PRESSURE": qnh,
            "AMBIENT PRESSURE": qnh,
            "BAROMETER PRESSURE": qnh,
            "AMBIENT IN CLOUD": 0.0,
            "TURBULENCE KT": float(w.get("turb_kt", 0.0)),
            "GUST KT": float(w.get("gust_kt", 0.0)),
        }
