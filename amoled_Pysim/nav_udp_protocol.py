"""Version 1 navigation snapshot datagrams shared with the IMOLED firmware."""

from dataclasses import dataclass, replace
import json
import math

from .comm_and_io import (
    MapOrientation,
    MainMenuCard,
    NavGpsStatus,
    NavSolution,
    OverlayType,
    RenderSnapshot,
    SettingKey,
    build_render_snapshot,
    clock_hhmm_from_timestamp,
)
from .state_machine import NavSubState, PowerLevel, SystemState
from .osm_render_tiles import MAX_RENDER_TILES


@dataclass(frozen=True)
class ScenarioInfo:
    id: int
    status: str
    first_seq: int
    change: int
    start_ms: int
    change_ms: int
    sent_ms: int


@dataclass(frozen=True)
class NavDatagram:
    boot_id: int
    seq: int
    sim_time_sec: float
    snapshot: RenderSnapshot
    active_tiles: tuple[tuple[int, int, int], ...]
    has_fix: bool
    power_simulated: bool
    track_status: str
    scenario: ScenarioInfo | None = None
    render_tiles: tuple[tuple[int, int, int], ...] | None = None


def _integer(value, name, minimum, maximum):
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be an integer in {minimum}..{maximum}")
    return value


def _number(value, name, minimum, maximum):
    if type(value) not in (int, float) or not minimum <= value <= maximum or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number in {minimum}..{maximum}")
    return float(value)


def _boolean(value, name):
    if type(value) is not bool:
        raise ValueError(f"{name} must be a boolean")
    return value


def _enum(enum_type, value, name):
    if not isinstance(value, str):
        raise ValueError(f"{name} must be a string")
    try:
        return enum_type(value)
    except ValueError as exc:
        raise ValueError(f"invalid {name}: {value!r}") from exc


def parse_nav_datagram(data: bytes) -> NavDatagram:
    if len(data) > 8192:
        raise ValueError("datagram exceeds 8192 bytes")
    try:
        message = json.loads(data.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError, RecursionError) as exc:
        raise ValueError(f"invalid JSON datagram: {exc}") from exc
    if not isinstance(message, dict):
        raise ValueError("datagram must be an object")

    def field(name):
        if name not in message:
            raise ValueError(f"missing field: {name}")
        return message[name]

    if field("msg_type") != "NAV_RENDER_SNAPSHOT" or type(field("version")) is not int or field("version") != 1:
        raise ValueError("unsupported message type or version")
    boot_id = _integer(field("boot_id"), "boot_id", 0, 2**32 - 1)
    seq = _integer(field("seq"), "seq", 0, 2**64 - 1)
    sim_time = _number(field("sim_time_sec"), "sim_time_sec", 0, 1e15)
    zoom = _integer(field("zoom"), "zoom", 11, 16)
    raw_tiles = field("active_tiles")
    if not isinstance(raw_tiles, list) or len(raw_tiles) > 5:
        raise ValueError("active_tiles must contain at most five tiles")
    tiles = []
    for raw in raw_tiles:
        if not isinstance(raw, list) or len(raw) != 3:
            raise ValueError("each active tile must be a three-element array")
        tile = (
            _integer(raw[0], "tile zoom index", 0, 5),
            _integer(raw[1], "tile x", -(2**31), 2**31 - 1),
            _integer(raw[2], "tile y", -(2**31), 2**31 - 1),
        )
        if tile[0] != zoom - 11 or tile in tiles:
            raise ValueError("tile zoom must match zoom and tiles must be unique")
        tiles.append(tile)
    render_tiles = None
    if "render_tiles" in message:
        raw_render = message["render_tiles"]
        if not isinstance(raw_render, list) or not 1 <= len(raw_render) <= MAX_RENDER_TILES:
            raise ValueError("render_tiles must contain 1..16 OSM tiles")
        render_tiles = []
        for raw in raw_render:
            if not isinstance(raw, list) or len(raw) != 3:
                raise ValueError("each render tile must be a three-element array")
            tile = (_integer(raw[0], "OSM zoom", zoom, zoom),
                    _integer(raw[1], "OSM x", 0, (1 << zoom) - 1),
                    _integer(raw[2], "OSM y", 0, (1 << zoom) - 1))
            if tile in render_tiles:
                raise ValueError("duplicate render tile")
            render_tiles.append(tile)
        render_tiles = tuple(render_tiles)
    pan = field("pan_offset_px")
    if not isinstance(pan, list) or len(pan) != 2:
        raise ValueError("pan_offset_px must be a two-element array")
    pan = (
        _number(pan[0], "pan_offset_px", -1e7, 1e7),
        _number(pan[1], "pan_offset_px", -1e7, 1e7),
    )
    heading = _number(field("heading_deg"), "heading_deg", 0, 360)
    if heading == 360:
        raise ValueError("heading_deg must be less than 360")

    solution = NavSolution(
        lat=_number(field("lat"), "lat", -90, 90),
        lon=_number(field("lon"), "lon", -180, 180),
        speed_kmh=_number(field("speed_kmh"), "speed_kmh", 0, 1e7),
        heading_deg=heading,
        distance_km=_number(field("distance_km"), "distance_km", 0, 1e12),
        elev_gain_m=_number(field("elev_gain_m"), "elev_gain_m", 0, 1e12),
        gps_status=_enum(NavGpsStatus, field("gps_status"), "gps_status"),
        gps_lost_sec=_number(field("gps_lost_sec"), "gps_lost_sec", 0, 1e15),
        pos_uncertainty_m=_number(field("pos_uncertainty_m"), "pos_uncertainty_m", 0, 1e12),
        active_tiles=tuple(tiles),
    )
    state = _enum(SystemState, field("state"), "state")
    rec_state = _enum(NavSubState, field("rec_state"), "rec_state")
    page = message.get("page", "MAP")
    if page not in ("MAP", "STATS"):
        raise ValueError("invalid page")
    recording_elapsed_sec = _number(
        message.get("recording_elapsed_sec", 0.0), "recording_elapsed_sec", 0, 1e15
    )
    clock_hhmm = message.get("clock_hhmm")
    if clock_hhmm is None:
        clock_hhmm = clock_hhmm_from_timestamp(sim_time)
    elif not isinstance(clock_hhmm, str):
        raise ValueError("clock_hhmm must be a string or null")
    track_status = field("track_status")
    if track_status not in ("PLAYING", "SD_ERROR", "TRACK_ERROR"):
        raise ValueError("invalid track_status")
    power_simulated = _boolean(field("power_simulated"), "power_simulated")
    has_fix = _boolean(field("has_fix"), "has_fix")
    scenario = None
    if "scenario" in message:
        raw = message["scenario"]
        if not isinstance(raw, dict):
            raise ValueError("scenario must be an object")
        try:
            status = raw["status"]
            if status not in ("running", "complete", "aborted"):
                raise ValueError("invalid scenario status")
            scenario = ScenarioInfo(
                id=_integer(raw["id"], "scenario id", 1, 2**32 - 1),
                status=status,
                first_seq=_integer(raw["first_seq"], "scenario first_seq", 0, seq),
                change=_integer(raw["change"], "scenario change", 0, 2**32 - 1),
                start_ms=_integer(raw["start_ms"], "scenario start_ms", 0, 2**32 - 1),
                change_ms=_integer(raw["change_ms"], "scenario change_ms", 0, 2**32 - 1),
                sent_ms=_integer(raw["sent_ms"], "scenario sent_ms", 0, 2**32 - 1),
            )
        except KeyError as exc:
            raise ValueError(f"missing scenario field: {exc.args[0]}") from exc
    if not has_fix and solution.gps_status == NavGpsStatus.GPS:
        raise ValueError("GPS status requires a fix")
    snapshot = build_render_snapshot(
        solution,
        state=state.value,
        batt_pct=_integer(field("batt_pct"), "batt_pct", 0, 100),
        charger_connected=_boolean(field("charger_connected"), "charger_connected"),
        map_orientation=_enum(MapOrientation, field("map_orientation"), "map_orientation"),
        rec_state=rec_state.value,
        recording_elapsed_sec=recording_elapsed_sec,
        clock_hhmm=clock_hhmm,
        power_level=_enum(PowerLevel, message.get("power_level", "NORMAL"), "power_level").value,
        main_menu_selection=_enum(
            MainMenuCard, message.get("main_menu_selection", "NAVIGATION"), "main_menu_selection"
        ),
        brightness_pct=_integer(field("brightness_pct"), "brightness_pct", 0, 100),
        zoom=zoom,
        active_overlay=_enum(OverlayType, field("active_overlay"), "active_overlay"),
        pan_active=_boolean(field("pan_active"), "pan_active"),
        pan_offset_px=pan,
        settings_selection=_enum(SettingKey, field("settings_selection"), "settings_selection"),
    )
    snapshot = replace(snapshot, page=page)
    return NavDatagram(
        boot_id, seq, sim_time, snapshot, tuple(tiles), has_fix, power_simulated, track_status,
        scenario, render_tiles,
    )


class SequenceGuard:
    """Reject duplicate or older packets, including packets from retired boots."""

    def __init__(self):
        self._sources = {}

    def accept(self, source: str, message: NavDatagram) -> bool:
        if source not in self._sources:
            if len(self._sources) >= 32:
                raise ValueError("too many UDP sources")
            self._sources[source] = (message.boot_id, message.seq, message.sim_time_sec, set())
            return True
        boot, seq, sim_time, retired = self._sources[source]
        if message.boot_id == boot:
            if message.seq <= seq or message.sim_time_sec <= sim_time:
                return False
            self._sources[source] = (boot, message.seq, message.sim_time_sec, retired)
            return True
        if message.boot_id in retired:
            return False
        if len(retired) >= 64:
            raise ValueError("too many boot sessions for UDP source")
        retired.add(boot)
        self._sources[source] = (message.boot_id, message.seq, message.sim_time_sec, retired)
        return True
