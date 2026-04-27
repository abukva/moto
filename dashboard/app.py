import re

import pandas as pd
import plotly.express as px
import plotly.graph_objects as go
import streamlit as st
from plotly.subplots import make_subplots

LOCATION_RE = re.compile(r"\s*\([^()]*\.rs:\d+\)\s*$")

GPS_COLS = [
    "local_ts_ns", "utc_year", "utc_month", "utc_day", "utc_hour", "utc_min",
    "utc_sec", "utc_nanosec", "fix_type", "num_sat", "lat_deg", "lon_deg",
    "height_msl_m", "h_acc_m", "v_acc_m", "ground_speed_mps", "heading_deg",
    "speed_acc_mps", "heading_acc_deg", "pdop",
]
GYRO_COLS = [
    "local_ts_ns", "qw", "qx", "qy", "qz",
    "ax", "ay", "az", "gx", "gy", "gz", "heading_acc",
]
TEMP_COLS = ["local_ts_ns", "temperature_c", "pressure_pa", "humidity_pct"]


def parse_log(text: str):
    gps, gyro, temp = [], [], []
    kinds = (
        ("GPS,", GPS_COLS, gps),
        ("GYRO,", GYRO_COLS, gyro),
        ("TEMP,", TEMP_COLS, temp),
    )
    for raw in text.splitlines():
        line = LOCATION_RE.sub("", raw)
        for prefix, cols, bucket in kinds:
            idx = line.find(prefix)
            if idx < 0:
                continue
            parts = line[idx + len(prefix):].split(",")
            if len(parts) != len(cols):
                break
            try:
                bucket.append([float(p.strip()) for p in parts])
            except ValueError:
                pass
            break
    return (
        pd.DataFrame(gps, columns=GPS_COLS),
        pd.DataFrame(gyro, columns=GYRO_COLS),
        pd.DataFrame(temp, columns=TEMP_COLS),
    )


def with_time_axis(df, t0_ns):
    if df.empty:
        return df
    df = df.copy()
    df["t_s"] = (df["local_ts_ns"] - t0_ns) / 1e9
    df["t_utc"] = pd.to_datetime(df["local_ts_ns"], unit="ns", utc=True)
    return df


st.set_page_config(page_title="Moto logger", layout="wide")
st.title("Moto data logger")

uploaded = st.file_uploader("Upload .log file (RTT output from `read` binary)")
if uploaded is None:
    st.info("Drop your log file to start.")
    st.stop()

text = uploaded.read().decode("utf-8", errors="replace")
gps_df, gyro_df, temp_df = parse_log(text)

SESSION_GAP_NS = 5 * 60 * 1_000_000_000  # 5 min


def find_sessions(dfs, gap_ns=SESSION_GAP_NS):
    all_ts = pd.concat(
        [df["local_ts_ns"] for df in dfs if not df.empty],
        ignore_index=True,
    ).sort_values().to_numpy()
    if len(all_ts) == 0:
        return []
    starts = [all_ts[0]]
    ends = []
    for prev, cur in zip(all_ts[:-1], all_ts[1:]):
        if cur - prev > gap_ns:
            ends.append(prev)
            starts.append(cur)
    ends.append(all_ts[-1])
    return list(zip(starts, ends))


sessions = find_sessions((gps_df, gyro_df, temp_df))
if not sessions:
    st.warning("No records in log.")
    st.stop()

def session_label(i, s, e):
    start = pd.to_datetime(s, unit="ns", utc=True)
    end = pd.to_datetime(e, unit="ns", utc=True)
    dur = (end - start).total_seconds() / 60
    return f"#{i + 1}  {start:%Y-%m-%d %H:%M:%S} UTC  ({dur:.1f} min)"


labels = [session_label(i, s, e) for i, (s, e) in enumerate(sessions)]
choice = st.selectbox("Recording session", labels, index=len(labels) - 1)
s_ns, e_ns = sessions[labels.index(choice)]


def clip(df):
    if df.empty:
        return df
    return df[(df["local_ts_ns"] >= s_ns) & (df["local_ts_ns"] <= e_ns)].reset_index(drop=True)


gps_df = clip(gps_df)
gyro_df = clip(gyro_df)
temp_df = clip(temp_df)

c1, c2, c3 = st.columns(3)
c1.metric("GPS records", len(gps_df))
c2.metric("IMU records", len(gyro_df))
c3.metric("Env records", len(temp_df))

starts = [df["local_ts_ns"].min() for df in (gps_df, gyro_df, temp_df) if not df.empty]
t0_ns = min(starts) if starts else 0
gps_df = with_time_axis(gps_df, t0_ns)
gyro_df = with_time_axis(gyro_df, t0_ns)
temp_df = with_time_axis(temp_df, t0_ns)

if not gps_df.empty:
    fixed = gps_df[(gps_df["fix_type"] >= 2) & (gps_df["lat_deg"].abs() > 0.01)]
    if not fixed.empty:
        st.subheader("Route")
        route = px.scatter_mapbox(
            fixed,
            lat="lat_deg", lon="lon_deg",
            color="ground_speed_mps",
            hover_data=["t_utc", "num_sat", "height_msl_m", "heading_deg", "pdop"],
            zoom=14, height=520,
            color_continuous_scale="Viridis",
        )
        route.update_layout(
            mapbox_style="open-street-map",
            margin=dict(l=0, r=0, t=0, b=0),
        )
        st.plotly_chart(route, use_container_width=True)
    else:
        st.warning("No GPS fixes \u2265 2D yet — skipping map.")

    st.subheader("GPS")
    g = make_subplots(
        rows=2, cols=2, shared_xaxes=True,
        subplot_titles=("Speed (m/s)", "Altitude MSL (m)", "Satellites", "PDOP"),
    )
    g.add_trace(go.Scatter(x=gps_df["t_utc"], y=gps_df["ground_speed_mps"]), row=1, col=1)
    g.add_trace(go.Scatter(x=gps_df["t_utc"], y=gps_df["height_msl_m"]), row=1, col=2)
    g.add_trace(go.Scatter(x=gps_df["t_utc"], y=gps_df["num_sat"]), row=2, col=1)
    g.add_trace(go.Scatter(x=gps_df["t_utc"], y=gps_df["pdop"]), row=2, col=2)
    g.update_xaxes(title_text="UTC", row=2, col=1)
    g.update_xaxes(title_text="UTC", row=2, col=2)
    g.update_xaxes(showspikes=True, spikemode="across", spikesnap="cursor", spikethickness=1)
    g.update_layout(height=500, showlegend=False, hovermode="x unified", spikedistance=-1)
    st.plotly_chart(g, use_container_width=True)

if not temp_df.empty:
    st.subheader("Environment (BME280)")
    e = make_subplots(
        rows=1, cols=3, shared_xaxes=True,
        subplot_titles=("Temperature (\u00b0C)", "Pressure (Pa)", "Humidity (%)"),
    )
    e.add_trace(go.Scatter(x=temp_df["t_utc"], y=temp_df["temperature_c"]), row=1, col=1)
    e.add_trace(go.Scatter(x=temp_df["t_utc"], y=temp_df["pressure_pa"]), row=1, col=2)
    e.add_trace(go.Scatter(x=temp_df["t_utc"], y=temp_df["humidity_pct"]), row=1, col=3)
    e.update_xaxes(title_text="UTC", showspikes=True, spikemode="across", spikesnap="cursor", spikethickness=1)
    e.update_layout(height=340, showlegend=False, hovermode="x unified", spikedistance=-1)
    st.plotly_chart(e, use_container_width=True)

if not gyro_df.empty:
    st.subheader("IMU (BNO085)")
    i = make_subplots(
        rows=3, cols=1, shared_xaxes=True,
        subplot_titles=("Gyro (rad/s)", "Linear accel (m/s\u00b2)", "Rotation quaternion"),
    )
    for c in ("gx", "gy", "gz"):
        i.add_trace(go.Scatter(x=gyro_df["t_utc"], y=gyro_df[c], name=c), row=1, col=1)
    for c in ("ax", "ay", "az"):
        i.add_trace(go.Scatter(x=gyro_df["t_utc"], y=gyro_df[c], name=c), row=2, col=1)
    for c in ("qw", "qx", "qy", "qz"):
        i.add_trace(go.Scatter(x=gyro_df["t_utc"], y=gyro_df[c], name=c), row=3, col=1)
    i.update_xaxes(title_text="UTC", row=3, col=1)
    i.update_xaxes(showspikes=True, spikemode="across", spikesnap="cursor", spikethickness=1)
    i.update_layout(height=720, hovermode="x unified", spikedistance=-1)
    st.plotly_chart(i, use_container_width=True)
