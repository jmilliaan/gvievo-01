"""The `state` and `connection` bodies of the station contract (sections 3, 5, 6, 7). Pure.

A subset of VDA5050 3.0.0, NOT compliant (contract section 10). `build_state` takes one StateView, the
newest of each ROS input, and returns the body without its header fields: the bridge publishes when the
body changed or 1 s has passed. Display fields say what the AGV believes. None of it is a permission.
"""

from __future__ import annotations

import dataclasses
import math

from amr_station.vda_order import canonical_order, is_swap, valid_key, waits

LINE_HOLD, LINE_FAULT = 3, 5  # LineState
# ModeState: a layer change or start under way.
MODE_STARTUP = (0, 4, 6)  # STARTING, TRANSITIONING, STOPPING
MODE_LINE = 7
TROLLEY_ABSENT, TROLLEY_PRESENT = 1, 2  # TrolleyState.state
FIELD_CLEAR = 1  # TrolleyState.rear_field
LOAD = {"loadType": "TROLLEY", "loadPosition": "rear"}
ACTION_KEYS = (("att_status", "ATT"), ("mw_status", "MW"), ("me_status", "ME"))
# A pair's waits in sequence order (ATT, MW-a, MW-b, ME-b, ME-a) -> OrderState fields
PAIR_KEYS = ("att_status", "mw_status", "mw2_status", "me2_status", "me_status")
# A BTU lap's waits (contract v1.3): ATT, then the swaps, closer first. OrderState has no swap fields: the
# job reuses mw_status and mw2_status for them (2026-11-13, no amr_interfaces change), me/me2 stay "".
SWAP_KEYS = ("att_status", "mw_status", "mw2_status")
# powerSupply.batteryVoltage (contract v1.6 section 5, 2026-12-03): display only, the station decides
# nothing from it. The lower drive main supply (40A4h) from drive_node's monitor poll, via DriveStatus.
BATTERY_MAX_AGE_S = 10.0  # DriveStatus older than this: drive_node or its bus is gone, the key is left out
LINK_DISARMED = "disarmed"  # canopen.DISARMED: the monitor does not poll, its last values are stale


def _action_rows(site, o: dict) -> list:
    """[(OrderState field, action id suffix, nodeId)] of the order's waits, in sequence order."""
    key = o.get("machine", "")
    if not key or not valid_key(site, key):
        return [(f, sfx, "") for f, sfx in ACTION_KEYS]
    w = waits(site, key)
    if is_swap(site, key):
        fields = list(SWAP_KEYS[: len(w)])
    else:
        fields = [f for f, _ in ACTION_KEYS] if len(w) == 3 else list(PAIR_KEYS)
    return [(f, sfx, nid) for f, (nid, sfx, _seq) in zip(fields, w, strict=True)]


@dataclasses.dataclass(frozen=True)
class StateView:
    """The newest of each input. order is OrderState's fields, or None when it is older than 3 s."""

    order: dict | None
    mode: int | None = None  # ModeState.mode
    layer_ready: bool = False
    panel_valid: bool = False
    panel_auto: bool = False
    line_state: int | None = None  # LineState.state
    hold_cause: str = ""
    line_code: str = ""
    field_fresh: bool = False  # MuxState
    protective_clear: bool = False
    refusal: dict | None = None  # the bridge's one slot: {type, order_id, reason}
    instant_states: tuple = ()  # [{actionId, actionType, actionStatus}]
    instant_errors: tuple = ()  # [{errorType, actionId, orderId[, reason]}]
    emergency: int | None = None  # PanelState.emergency of a fresh, valid panel image; None = unknown
    zone_requests: tuple | None = None  # contract v1.6 13.2; None: not zone-capable, the key is left out
    zone_error: tuple = ("", "")  # (errorType, requestId): ZONE_REQUEST_REJECTED / ZONE_RELEASE_LOST
    battery_v: float | None = None  # battery_voltage(); None: no fresh reading, the key is left out


def battery_voltage(left_v, right_v, link_state: str, age_s: float | None) -> float | None:
    """The lower of the two drives' bus voltages in V, to 0.1 V, or None when either has no fresh reading:
    no DriveStatus (age_s None) or one older than BATTERY_MAX_AGE_S, a disarmed link (the monitor stopped
    polling), or a drive whose last read did not answer (NaN). Never 0, never a held value."""
    if age_s is None or age_s > BATTERY_MAX_AGE_S or link_state == LINK_DISARMED:
        return None
    try:
        volts = (float(left_v), float(right_v))
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(x) and x > 0.0 for x in volts):
        return None
    return round(min(volts), 1)


def operating_mode(v: StateView) -> str:
    if v.order is None or v.mode is None or v.mode in MODE_STARTUP:
        return "STARTUP"
    if v.mode == MODE_LINE and v.layer_ready and v.panel_valid and v.panel_auto:
        return "AUTOMATIC"
    return "MANUAL"


def _ref(*pairs) -> list:
    return [{"referenceKey": k, "referenceValue": str(val)} for k, val in pairs]


def _order_errors(o: dict, order_id: str) -> list:
    out = []
    if o.get("cancelled_reason"):
        e = {
            "errorType": "DEPARTURE_CANCELLED",
            "errorLevel": "WARNING",
            "errorReferences": _ref(("orderId", order_id), ("reason", o["cancelled_reason"])),
        }
        if o.get("cancelled_text"):
            e["errorDescription"] = o["cancelled_text"]
        out.append(e)
    if o.get("aborted_reason"):
        e = {
            "errorType": "TRIP_ABORTED",
            "errorLevel": "CRITICAL",
            "errorReferences": _ref(("orderId", order_id)),
        }
        if o.get("aborted_text"):
            e["errorDescription"] = o["aborted_text"]
        out.append(e)
    return out


def _start_refused(o: dict, order_id: str, site) -> list:
    node, reason = o.get("start_refused_node", ""), o.get("start_refused_reason", "")
    if not reason or not order_id:
        return []
    suffix = {nid: sfx for _f, sfx, nid in _action_rows(site, o) if nid}.get(node)
    if suffix is None:
        return []
    return [
        {
            "errorType": "START_REFUSED",
            "errorLevel": "WARNING",
            "errorReferences": _ref(
                ("nodeId", node), ("actionId", f"{order_id}:{suffix}"), ("reason", reason)
            ),
        }
    ]


def _errors(v: StateView, site) -> list:
    o = v.order or {}
    order_id = o.get("order_id", "")
    out = _order_errors(o, order_id)
    if v.line_state == LINE_FAULT:
        out.append(
            {
                "errorType": "AGV_FAULT",
                "errorLevel": "CRITICAL",
                "errorReferences": _ref(("code", v.line_code)),
            }
        )
    if o and not o.get("active") and o.get("not_ready"):
        out.append(
            {
                "errorType": "NOT_READY",
                "errorLevel": "WARNING",
                "errorReferences": _ref(*[("reason", r) for r in o["not_ready"]]),
            }
        )
    if v.refusal:
        out.append(
            {
                "errorType": v.refusal["type"],
                "errorLevel": "WARNING",
                "errorReferences": _ref(
                    ("orderId", v.refusal["order_id"]), ("orderUpdateId", 0), ("reason", v.refusal["reason"])
                ),
            }
        )
    if o and o.get("machine"):
        out += _start_refused(o, order_id, site)
    if v.line_state == LINE_HOLD and v.hold_cause != "station":
        out.append(
            {
                "errorType": "AGV_HOLD",
                "errorLevel": "WARNING",
                "errorReferences": _ref(("holdCause", v.hold_cause), ("code", v.line_code)),
            }
        )
    if v.zone_error[0]:
        out.append(
            {
                "errorType": v.zone_error[0],
                "errorLevel": "CRITICAL" if v.zone_error[0] == "ZONE_RELEASE_LOST" else "WARNING",
                "errorReferences": _ref(("requestId", v.zone_error[1])),
            }
        )
    for e in v.instant_errors:
        refs = [("actionId", e["actionId"])]
        if e["errorType"] != "INVALID_INSTANT_ACTION":
            refs.append(("orderId", e.get("orderId", "")))
        if e.get("reason"):
            refs.append(("reason", e["reason"]))
        out.append({"errorType": e["errorType"], "errorLevel": "WARNING", "errorReferences": _ref(*refs)})
    return out


def build_state(v: StateView, site) -> dict:
    """The state body. No header fields: the bridge adds them when it publishes."""
    o = v.order or {}
    order_id = o.get("order_id", "")
    active = bool(o.get("active"))
    seq = int(o.get("last_node_seq", 0))
    nodes, edges = [], []
    if active and valid_key(site, o.get("machine", "")):
        canon = canonical_order(site, o["machine"], order_id)
        nodes = [
            {"nodeId": n["nodeId"], "sequenceId": n["sequenceId"], "released": True}
            for n in canon["nodes"]
            if n["sequenceId"] > seq
        ]
        edges = [
            {"edgeId": e["edgeId"], "sequenceId": e["sequenceId"], "released": True}
            for e in canon["edges"]
            if e["sequenceId"] > seq
        ]
    actions = [
        {"actionId": f"{order_id}:{suffix}", "actionType": "waitForTrigger", "actionStatus": o[key]}
        for key, suffix, _node in _action_rows(site, o)
        if o.get(key)
    ]
    body = {
        "orderId": order_id,
        "orderUpdateId": 0,
        "lastNodeId": o.get("last_node_id", ""),
        "lastNodeSequenceId": seq,
        "nodeStates": nodes,
        "edgeStates": edges,
    }
    trolley = o.get("trolley")
    if trolley == TROLLEY_ABSENT:
        body["loads"] = []
    elif trolley == TROLLEY_PRESENT:
        body["loads"] = [dict(LOAD)]  # unknown: the key is left out (contract section 7)
    body.update(
        {
            "driving": bool(o.get("driving")),
            "actionStates": actions,
            "instantActionStates": [dict(s) for s in v.instant_states],
            # stateOfCharge and charging are fixed placeholders (no charge estimate, no charge detection);
            # batteryVoltage is added below when there is a fresh reading.
            "powerSupply": {"stateOfCharge": 0, "charging": False},
            "operatingMode": operating_mode(v),
            "errors": _errors(v, site),
            "safetyState": {
                # The E-stop as the panel reads it (DI09, emergency plan Part B), or a run still held
                # on its terms ("estop": until the Start after the Reset). Display only (E7): the
                # bridge's behaviour does not change, and the order is not cancelled by it.
                # The contract's examples (section 6.2) pin the body, so no new key: the existing field.
                "activeEmergencyStop": "MANUAL" if v.emergency or v.hold_cause == "estop" else "NONE",
                "fieldViolation": not (v.field_fresh and v.protective_clear)
                or o.get("rear_field") != FIELD_CLEAR,
            },
        }
    )
    if v.battery_v is not None:
        body["powerSupply"]["batteryVoltage"] = v.battery_v
    if v.zone_requests is not None:
        body["zoneRequests"] = [dict(r) for r in v.zone_requests]  # contract v1.6 13.2, VDA5050 3.0
    return body


def connection_body(state: str) -> dict:
    return {"connectionState": state}
