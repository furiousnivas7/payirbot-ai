"""
PayirBot - the robot dashboard: everything needed while the robot is working,
and nothing else.

    streamlit run src/robot_dashboard.py

It only talks to robot.py (over the local socket, through RobotLink). It
never touches GPIO, the camera or the model: robot.py does all of that and
saves the results; this page shows them.

Shown, top to bottom:
  connection - controls (START / STOP; RESET only after a fault)
  live status (state, line, IR sensors, both ultrasonic distances)
  the plant being scanned now, and the latest scan with its photo
  totals and the diseased-plant history, the robot's event log
"""

import os
import time
from datetime import datetime

import streamlit as st

import config
import db
import robot_status_view as view
from robot_link import get_robot_link

st.set_page_config(page_title="PayirBot Robot", page_icon="🌱", layout="wide")

SOCKET = config.CONTROLLER_SOCKET_PATH
REFRESH_S = 1.0


@st.cache_resource
def robot_link():
    """One connection + heartbeat for the whole Streamlit process (all browser tabs share it)."""
    return get_robot_link(SOCKET)


def rerun():
    (getattr(st, "rerun", None) or st.experimental_rerun)()


def clock(epoch):
    return datetime.fromtimestamp(epoch).strftime("%H:%M:%S") if epoch else "-"


def show_image(column, path, caption=None):
    """st.image filling its column, on old Streamlit (use_column_width) and new (width='stretch')."""
    try:
        column.image(path, caption=caption, width="stretch")       # newer Streamlit
    except Exception:
        column.image(path, caption=caption, use_column_width=True)  # older Streamlit (e.g. 1.24)


def remember(outcome, success_text):
    """Show a command's result on the next run (buttons rerun the page)."""
    if outcome.ok:
        st.session_state["notice"] = ("success", success_text)
    else:
        st.session_state["notice"] = ("error", f"{outcome.command} refused: {outcome.code} {outcome.message}")


def draw_page():
    """Everything below the sidebar; redrawn about once a second."""
    LINK = robot_link()
    snap = LINK.snapshot()
    connected = snap.connection == "connected"
    status = (snap.status or {}) if connected else {}
    state = status.get("state")
    # The robot's results folder as it last reported it, kept on the shared link so the
    # history stays the same while robot.py is down.
    if status.get("dataDir"):
        LINK.payirbot_data_dir = status["dataDir"]
    data_dir = getattr(LINK, "payirbot_data_dir", None) or db.DATA_DIR
    db_path = os.path.join(data_dir, "payirbot.db")


    # ── header + connection ───────────────────────────────────────────────────
    title_col, conn_col = st.columns([3, 2])
    title_col.title("🌱 PayirBot")
    title_col.caption("Line-following crop inspection robot")
    with conn_col:
        if connected:
            st.success(f"🟢 Robot connected · {view.state_label(state)}")
        elif snap.connection == "connecting":
            st.info("⏳ Connecting to the robot...")
        else:
            st.error("🔴 Robot program not reachable")

    if snap.connection == "connecting":
        # First connection attempt still running: wait for it before drawing the
        # rest, so the page does not first show another history and then swap it.
        time.sleep(0.3)
        rerun()

    if not connected:
        st.warning(
            f"robot.py is not running (or not on this socket: `{SOCKET}`). Start it on the Raspberry Pi, "
            "then this page connects by itself:"
        )
        st.code(f".venv/bin/python src/robot.py --hardware gpio --socket {SOCKET}", language="bash")
        if snap.last_error:
            st.caption(f"Last error: {snap.last_error}")

    if snap.reconnected:
        note_col, ok_col = st.columns([5, 1])
        note_col.info("The connection to the robot was lost and came back. The robot stopped when it was lost "
                      "and has not moved since. Press OK, then START when ready.")
        if ok_col.button("OK", key="ack"):
            LINK.acknowledge_reconnect()
            rerun()


    # ── controls ──────────────────────────────────────────────────────────────
    start_col, stop_col = st.columns(2)
    latched = state in ("EMERGENCY_STOP", "ERROR")
    if start_col.button("▶️ START", use_container_width=True, disabled=not connected or latched or snap.reconnected,
                        help="Follow the line; scan plants on the way"):
        remember(LINK.continue_moving(), "Robot started")
        rerun()
    if stop_col.button("🛑 STOP", type="primary", use_container_width=True,
                       help="Stops the motors at once. Press START to go again."):
        # A normal stop first. If the robot does not confirm it (the connection is
        # busy or broken), use the emergency route on a fresh connection instead:
        # stopping must never depend on one connection.
        outcome = LINK.command("STOP")
        if outcome.ok:
            st.session_state["notice"] = ("success", "Robot stopped.")
        else:
            outcome = LINK.emergency_stop()
            st.session_state["notice"] = (
                ("success", "Robot stopped (emergency route). Press RESET, then START, to go again.")
                if outcome.ok else
                ("error", f"⚠️ STOP NOT CONFIRMED ({outcome.code} {outcome.message}). "
                          "Switch off the motor power now."))
        rerun()

    notice = st.session_state.pop("notice", None)
    if notice:
        {"success": st.success, "error": st.error}[notice[0]](notice[1])

    if latched:
        st.error(f"{view.state_label(state)}: {status.get('stateReason', '')}")
        confirm_col, reset_col = st.columns([3, 1])
        confirm = confirm_col.checkbox("I checked the robot and its surroundings - it is safe", key="reset_ok")
        if reset_col.button("RESET", disabled=not confirm, use_container_width=True):
            remember(LINK.command("RESET"), "Reset. The robot stays stopped until START.")
            rerun()

    st.divider()


    # ── live status ───────────────────────────────────────────────────────────
    # One placeholder for the whole live section: when the robot disconnects it is
    # replaced as a whole, so no faded leftovers of the last status stay on the page.
    live = st.empty()
    if connected and status:
        with live.container():
            line = status.get("line") or {}
            plant = status.get("plant") or {}
            motors = status.get("motors") or {}
            cells = [
                ("State", view.state_label(state)),
                ("Line", view.line_text(line)),
                ("Left ultrasonic", view.distance_text(plant.get("leftCm"), plant.get("leftArmed", True))),
                ("Right ultrasonic", view.distance_text(plant.get("rightCm"), plant.get("rightArmed", True))),
            ]
            for column, (label, value) in zip(st.columns(4), cells):
                column.caption(label)
                column.markdown(f"#### {value}")
            servo = status.get("servoAngle")
            st.caption(
                f"IR S1→S5: `{view.ir_pattern(line.get('sensors'))}` · motors L {motors.get('leftSpeed', 0):.0%} "
                f"R {motors.get('rightSpeed', 0):.0%} · driver {'ON' if motors.get('standby') else 'off'} · "
                f"camera {'off' if servo is None else f'{servo:+.0f}°'} · plant trigger ≤ {plant.get('triggerCm', '-')} cm"
                f" · {status.get('stateReason', '')}"
            )

            scanning = view.scan_text(plant.get("scanning"))
            if scanning:
                st.info(f"📷 {scanning}")
            elif plant.get("pending"):
                st.info(f"📷 Plant detected on the {', '.join(plant['pending'])} side - scanning next")

            # ── latest scan ──
            st.subheader("Latest scan")
            photo_col, result_col = st.columns([3, 2])
            photo = status.get("latestPhoto")
            with photo_col:
                if photo and os.path.exists(photo["path"]):
                    show_image(st, photo["path"],
                               caption=f"{photo['side']} side · {clock(photo['at'])} · photo {photo['attempt']}")
                else:
                    st.caption("No photo taken yet.")
            with result_col:
                result = plant.get("lastResult")
                level, text = view.result_summary(result)
                {"success": st.success, "error": st.error, "warning": st.warning}.get(level, st.caption)(text)
                if result:
                    st.caption(f"at {clock(result.get('at'))}")
                st.caption(f"{plant.get('scansDone', 0)} plant(s) inspected since robot.py started")
                with st.expander("📷 Scan by hand"):
                    side = st.radio("Camera side", ["left", "centre", "right"], index=1, horizontal=True)
                    if st.button("Scan now", disabled=latched):
                        remember(LINK.command("SCAN_PLANT", side=side), f"Scanning the {side} side")
                        rerun()

            st.caption("⚠️ No front obstacle sensor: the robot does not stop for things in front of it.")
            st.divider()


    # ── totals + history ──────────────────────────────────────────────────────
    if os.path.exists(db_path):
        total, healthy, diseased = db.get_summary_stats(db_path)
        records = db.get_disease_inspections(db_path)
    else:
        total = healthy = diseased = 0
        records = []

    c1, c2, c3 = st.columns(3)
    c1.metric("Plants inspected", total)
    c2.metric("Healthy", healthy)
    c3.metric("Diseased", diseased)

    st.subheader(f"Diseased plants ({len(records)})")
    if not records:
        st.caption("None found yet.")
    for plant_number, disease, confidence, image_path, timestamp in records[:20]:
        img_col, text_col = st.columns([1, 5])
        if os.path.exists(image_path):
            show_image(img_col, image_path)
        text_col.markdown(f"**Plant {plant_number}** · ⚠️ {disease}")
        text_col.caption(f"{confidence * 100:.0f}% confidence · {timestamp}")
    if len(records) > 20:
        st.caption(f"... and {len(records) - 20} older.")

    if connected and status.get("events"):
        with st.expander("Robot log"):
            for event in reversed(status["events"]):
                st.text(f"{clock(event['at'])}  {event['type']:<18} {event['detail']}")

    st.caption(f"Results: {db_path}")


# ── live refresh ──────────────────────────────────────────────────────────
live_refresh = st.sidebar.checkbox("Live refresh", value=True)
if hasattr(st, "fragment"):
    # Newer Streamlit: the page body redraws itself every REFRESH_S as a fragment.
    # Each redraw finishes normally, so nothing stale (e.g. the last status after
    # the robot stopped) is left behind on the page.
    st.fragment(run_every=REFRESH_S if live_refresh else None)(draw_page)()
else:
    # Older Streamlit (no fragments): draw, then rerun the whole page.
    draw_page()
    if live_refresh:
        # Sleep in small steps so a click (e.g. STOP) is handled within ~0.1 s.
        tick = st.empty()
        for _ in range(int(REFRESH_S / 0.1)):
            time.sleep(0.1)
            tick.empty()
        rerun()
