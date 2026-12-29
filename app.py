import streamlit as st
import pandas as pd

from optimizer import run_optimization


st.set_page_config(
    page_title="GreenRoute Optimization",
    page_icon="🌱",
    layout="wide",
)

st.title("🌱 GreenRoute Optimization")
st.caption(
    "Multi-objective Load-dependent Green Vehicle Routing "
    "with Freshness Degradation"
)
st.divider()

# ------------------------------------------------------------
# SIDEBAR: INPUT DAN KONFIGURASI
# ------------------------------------------------------------
st.sidebar.header("Model Configuration")

vehicle_capacity = st.sidebar.number_input(
    "Vehicle Capacity (portions)",
    min_value=1,
    value=1000,
    step=50,
)

num_vehicles = st.sidebar.number_input(
    "Number of Vehicles",
    min_value=1,
    max_value=10,
    value=3,
    step=1,
)

st.sidebar.subheader("Objective Evaluation Weights")
omega1 = st.sidebar.slider(
    "Emission Weight (ω1)",
    min_value=0.0,
    max_value=1.0,
    value=0.6,
    step=0.05,
)
omega2 = st.sidebar.slider(
    "Freshness Weight (ω2)",
    min_value=0.0,
    max_value=1.0,
    value=0.4,
    step=0.05,
)

st.sidebar.caption(
    "Bobot ditampilkan sesuai input. Pada kode asli, "
    "weighted objective dihitung setelah solver menemukan rute."
)

st.sidebar.subheader("Cost Parameters")
carbon_cost = st.sidebar.number_input(
    "Carbon Price (Rp/kg CO₂)",
    min_value=0,
    value=2500,
    step=100,
)
emission_factor = st.sidebar.number_input(
    "Emission Factor (kg CO₂/km at full load)",
    min_value=0.0,
    value=0.9,
    step=0.05,
    format="%.2f",
)
beta_original = st.sidebar.number_input(
    "Original Freshness Penalty (Rp/minute)",
    min_value=0,
    value=5000,
    step=500,
)

time_limit = st.sidebar.number_input(
    "Solver Time Limit (seconds)",
    min_value=1,
    max_value=600,
    value=30,
    step=5,
)

# ------------------------------------------------------------
# MAIN PAGE
# ------------------------------------------------------------
tab_overview, tab_input, tab_results = st.tabs(
    ["Overview", "Input Data", "Optimization Results"]
)

with tab_overview:
    st.subheader("Experiment Overview")
    st.write(
        "Aplikasi ini menjalankan model routing dari Eks.py "
        "menggunakan Google OR-Tools dengan Simulated Annealing."
    )

    c1, c2, c3 = st.columns(3)
    c1.metric("Total Demand", "2,140 portions")
    c2.metric("Vehicle Capacity", f"{vehicle_capacity:,} portions")
    c3.metric("Number of Vehicles", int(num_vehicles))

    st.info(
        "Catatan model: objective solver pada Eks.py adalah total jarak. "
        "Biaya emisi, freshness cost, dan weighted objective dihitung "
        "setelah solusi rute diperoleh."
    )

with tab_input:
    st.subheader("Input Data")
    st.markdown("**Demand sekolah (data tetap dari Eks.py)**")

    demand_data = pd.DataFrame({
        "Node": list(range(11)),
        "Location": [
            "SPPG",
            "TK Siwi Peni I",
            "TK Aisyiyah Kartoharjo",
            "SDN Oro-Oro Ombo",
            "SD Aisyiyah Kartoharjo",
            "SDN 01 Kartoharjo",
            "SDN 02 Kartoharjo",
            "SDN 03 Kartoharjo",
            "SDN 01 Kanigoro",
            "SD Islam Hudan Linnas",
            "SDK Santo Bavo",
        ],
        "Demand (portions)": [
            0, 120, 100, 250, 200, 250,
            220, 200, 250, 300, 250,
        ],
    })
    st.dataframe(demand_data, use_container_width=True, hide_index=True)
    st.caption(
        "Distance matrix, time matrix, dan time windows tetap mengikuti Eks.py."
    )

with tab_results:
    st.subheader("Optimization Results")
    st.write(
        "Pastikan parameter di sidebar sudah sesuai, kemudian jalankan solver."
    )

    run_button = st.button(
        "▶ Run Optimization",
        type="primary",
        use_container_width=True,
    )

    if run_button:
        try:
            with st.spinner("OR-Tools sedang mencari solusi..."):
                result = run_optimization(
                    vehicle_capacity=int(vehicle_capacity),
                    num_vehicles=int(num_vehicles),
                    omega1=float(omega1),
                    omega2=float(omega2),
                    carbon_cost=float(carbon_cost),
                    emission_factor=float(emission_factor),
                    beta_original=float(beta_original),
                    time_limit_seconds=int(time_limit),
                )

            if not result["success"]:
                st.error(result["message"])
            else:
                st.success(result["message"])
                summary = result["summary"]

                st.markdown("### Key Performance Indicators")
                m1, m2, m3 = st.columns(3)
                m1.metric(
                    "Total Distance",
                    f'{summary["total_distance_km"]:,.1f} km',
                )
                m2.metric(
                    "Total Emission",
                    f'{summary["total_emission_kg"]:,.3f} kg CO₂',
                )
                m3.metric(
                    "Emission Cost",
                    f'Rp {summary["total_emission_cost_rp"]:,.0f}',
                )

                m4, m5 = st.columns(2)
                m4.metric(
                    "Freshness Cost",
                    f'Rp {summary["total_freshness_cost"]:,.0f}',
                )
                m5.metric(
                    "Weighted Objective (Z)",
                    f'{summary["weighted_objective"]:,.2f}',
                )

                st.caption(
                    "Solver objective (distance): "
                    f'{summary["solver_objective_distance"]:,.0f} km-cost units'
                )

                st.markdown("### Vehicle Routes")
                for route in result["routes"]:
                    with st.expander(
                        f'Vehicle {route["vehicle"]} — '
                        f'{route["distance_km"]} km',
                        expanded=True,
                    ):
                        st.write(" → ".join(route["locations"]))
                        st.write(
                            f'Emission: {route["emission_kg"]:.3f} kg CO₂ | '
                            f'Freshness cost: Rp {route["freshness_cost"]:,.0f}'
                        )

                st.markdown("### Arc-level Details")
                arc_df = pd.DataFrame(result["arc_rows"])
                st.dataframe(
                    arc_df,
                    use_container_width=True,
                    hide_index=True,
                )

                st.markdown("### Route Summary")
                route_summary = pd.DataFrame([
                    {
                        "Vehicle": r["vehicle"],
                        "Route": " → ".join(r["locations"]),
                        "Distance (km)": r["distance_km"],
                        "Emission (kg CO₂)": r["emission_kg"],
                        "Freshness Cost (Rp)": r["freshness_cost"],
                    }
                    for r in result["routes"]
                ])
                st.dataframe(
                    route_summary,
                    use_container_width=True,
                    hide_index=True,
                )

                csv_data = arc_df.to_csv(index=False).encode("utf-8-sig")
                st.download_button(
                    "⬇ Download Arc Details (CSV)",
                    data=csv_data,
                    file_name="greenroute_arc_details.csv",
                    mime="text/csv",
                )

        except Exception as exc:
            st.exception(exc)
    else:
        st.info(
            "Belum ada hasil. Klik **Run Optimization** untuk menjalankan model."
        )
