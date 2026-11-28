# My-Rocket-Programs
import math
import matplotlib.pyplot as plt

# Constants
G0 = 9.80665
SECONDS_PER_HOUR = 3600.0
SECONDS_PER_DAY = 24 * SECONDS_PER_HOUR
EARTH_MU = 3.986004418e14
EARTH_RADIUS = 6_371_000.0
EARTH_ROTATION_RAD_S = 7.292115e-5
EARTH_ATMOSPHERE_EXIT_ALTITUDE_KM = 100.0
AIR_DENSITY_AT_SEA_LEVEL = 1.225
SCALE_HEIGHT = 8_500.0
DRAG_AREA = 10.0  # Cd * reference area, illustrative
MOON_MU = 4.9048695e12
MOON_ORBIT_RADIUS = 384_400_000.0
MOON_RADIUS = 1_737_400.0
MOON_ORBIT_PERIOD = 27.321661 * SECONDS_PER_DAY
MOON_MEAN_MOTION = 2 * math.pi / MOON_ORBIT_PERIOD
MOON_PHASE_AT_LAUNCH_DEG = 60.0
MOON_PHASE_AT_LAUNCH = math.radians(MOON_PHASE_AT_LAUNCH_DEG)
TARGET_STAGE1_BURN_SECONDS = 300.0
TARGET_STAGE1_TWR = 1.26
INITIAL_PITCH_DEG = 90.0
PITCH_SCHEDULE = (
    (0.0, 90.0),
    (30_000.0, 75.0),
    (40_000.0, 70.0),
    (50_000.0, 60.0),
    (60_000.0, 50.0),
    (70_000.0, 45.0),
    (80_000.0, 40.0),
    (90_000.0, 30.0),
    (100_000.0, 20.0),
    (120_000.0, 10.0),
    (140_000.0, 10.0),
    (150_000.0, 10.0),
)

# Illustrative turbopump assumptions. These are not engine specifications.
# Replace these values with qualified hardware data before using this model
# for any real vehicle.
TURBOPUMP_SPECS = {
    "Stage 1": {
        "hydrogen_rated_rpm": 37_076.0,
        "hydrogen_inlet_psi": 214.0,
        "hydrogen_outlet_psi": 7_037.0,
        "oxygen_rated_rpm": 30_381.0,
        "oxygen_inlet_psi": 390.0,
        "oxygen_outlet_psi": 4_793.0,
        "measured_efficiency": None,
    },
    "Stage 2": {
        "rated_rpm": 32_000.0,
        "measured_efficiency": None,
    },
    "Stage 3": {
        "rated_rpm": 38_000.0,
        "measured_efficiency": None,
    },
}
# Set these only from calibrated shaft-power and propellant-flow tests.
# Pump efficiency = hydraulic power / shaft power.
PUMP_EFFICIENCY_MEASUREMENTS = {
    "hydrogen": {
        "shaft_power_kw": None,
        "flow_kg_s": None,
        "density_kg_m3": None,
        "efficiency": None,
    },
    "oxygen": {
        "shaft_power_kw": None,
        "flow_kg_s": None,
        "density_kg_m3": None,
        "efficiency": None,
    },
}
MAX_DYNAMIC_PRESSURE_PA = 35_000.0
MAX_PUMP_SPEED_FRACTION = 1.05
MIN_PUMP_SPEED_FRACTION = 0.65
# Calibrated threshold for pump efficiency; no efficiency is assumed until
# shaft power and propellant flow are measured.
MIN_PUMP_EFFICIENCY = 0.75
TARGET_PUMP_EFFICIENCY = 0.95
TARGET_SPEED_MPH = 17_500.0
TARGET_TRANSLUNAR_FLYBY_SPEED_MPS = 11_100.0
STAGE_THROTTLE_PROFILES = {
    "Stage 1": (
        (0.0, 1.00),
        (25_000.0, 1.00),
        (45_000.0, 1.00),
        (150_000.0, 1.00),
    ),
    "Stage 2": (
        (0.0, 1.00),
        (150_000.0, 1.00),
        (300_000.0, 1.00),
        (500_000.0, 1.00),
    ),
    "Stage 3": (
        (0.0, 1.00),
        (1_000_000.0, 1.00),
    ),
}

# Apollo 11 reference data from NASA's mission overview. These are comparison
# targets only; the hypothetical vehicle below does not model Apollo hardware.
APOLLO_11_REFERENCE_SOURCE = (
    "https://www.nasa.gov/missions/apollo/apollo-11-mission-overview/"
)
APOLLO_11_EARTH_ORBIT_ALTITUDES_KM = (
    114 * 1.609344,
    116 * 1.609344,
)
APOLLO_11_TLI_START_SECONDS = 2 * SECONDS_PER_HOUR + 44 * 60
APOLLO_11_TLI_DURATION_SECONDS = 5 * 60 + 48
APOLLO_11_LOI_TIME_SECONDS = 75 * SECONDS_PER_HOUR + 50 * 60
APOLLO_11_LOI_DURATION_SECONDS = 357.5
APOLLO_11_FLIGHT_DURATION_SECONDS = (
    195 * SECONDS_PER_HOUR + 18 * 60 + 35
)

# Hypothetical stages: (name, dry mass kg, propellant kg, max thrust N, Isp s)
stages = [
    # Rated maximum thrust; the simulation also applies max_thrust_accel as a cap.
    ("Stage 1", 125_000, 2_000_000, 60_000_000, 300),
    ("Stage 2", 65_000, 610_000, 12_000_000, 370),
    ("Stage 3", 50_000, 500_000, 10_000_000, 450),
]
payload_mass = 100_000

# This caps thrust acceleration (before gravity and drag), not net acceleration.
max_thrust_accel =30.0
dt = 0.25
max_time = 900.0

propellant = [stage[2] for stage in stages]
initial_propellant = sum(propellant)
stage_index = 0

# Check whether Stage 1 thrust exceeds the vehicle's initial weight.
initial_mass = payload_mass + sum(stage[1] + stage[2] for stage in stages)
initial_gravity = EARTH_MU / EARTH_RADIUS**2
initial_twr = stages[0][3] / (initial_mass * initial_gravity)
stage1_name, stage1_dry_mass, stage1_propellant, _, stage1_isp = stages[0]
stage1_post_separation_mass = initial_mass - stage1_dry_mass - stage1_propellant
stage1_ideal_delta_v = (
    stage1_isp
    * G0
    * math.log(initial_mass / stage1_post_separation_mass)
)
stage1_propellant_fraction = stage1_propellant / initial_mass
stage1_fixed_mass = initial_mass - stage1_propellant
target_stage1_propellant = stage1_fixed_mass * (
    math.exp(
        TARGET_STAGE1_TWR
        * initial_gravity
        * TARGET_STAGE1_BURN_SECONDS
        / (stage1_isp * G0)
    )
    - 1
)
target_stage1_initial_mass = stage1_fixed_mass + target_stage1_propellant
target_stage1_initial_thrust = (
    TARGET_STAGE1_TWR * target_stage1_initial_mass * initial_gravity
)
stage1_constant_twr_burn_seconds = (
    stage1_isp
    * G0
    / (initial_twr * initial_gravity)
    * math.log(initial_mass / stage1_fixed_mass)
)
print(f"Initial mass: {initial_mass:,.0f} kg")
print(f"Initial thrust-to-weight ratio: {initial_twr:.2f}")
print(
    f"Stage 1 burn-time estimate at the current initial TWR, if TWR were "
    f"held constant: {stage1_constant_twr_burn_seconds:.1f} s"
)
print(
    f"For a {TARGET_STAGE1_BURN_SECONDS:.0f} s idealized burn at "
    f"TWR {TARGET_STAGE1_TWR:.2f}, a constant-TWR model estimates "
    f"{target_stage1_propellant:,.0f} kg of Stage 1 propellant "
    f"(current: {stage1_propellant:,.0f} kg) and "
    f"{target_stage1_initial_thrust / 1e6:.2f} MN initial thrust."
)
if target_stage1_initial_thrust > stages[0][3]:
    print(
        "That initial thrust exceeds the Stage 1 maximum in this model; "
        "the target cannot be met with the current engine limit."
    )
print(
    "These are idealized burn-duration estimates; they do not ensure "
    "the pitch schedule or trajectory will maintain altitude."
)
print(
    f"Stage 1 propellant fraction of launch mass: "
    f"{stage1_propellant_fraction:.1%}"
)
print(
    f"Stage 1 ideal delta-v estimate: "
    f"{stage1_ideal_delta_v:.0f} m/s "
    "(rocket equation; excludes gravity, drag, and steering losses)"
)

# 2D equatorial-plane model: launch eastward from the equator. Initial
# tangential speed includes Earth's rotation; lunar phase is an explicit
# illustrative assumption measured from the launch site's radial direction.
radius = EARTH_RADIUS
radial_speed = 0.0
tangential_speed = EARTH_ROTATION_RAD_S * EARTH_RADIUS
position_angle = 0.0
time = 0.0

times = [time]
altitudes_km = [0.0]
initial_speed_mph = tangential_speed * 2.236936
speeds_mph = [initial_speed_mph]
horizontal_speeds_mph = [initial_speed_mph]
moon_distances_km = []
pitch_degrees_history = [INITIAL_PITCH_DEG]
fuel_burned_tonnes = [0.0]
fuel_flow_kg_s = [0.0]
thrust_accelerations = [0.0]
net_accelerations = [0.0]
stage_events = []
pump_speeds_rpm = [0.0]
pump_efficiencies = [None]
pump_statuses = ["Prelaunch"]
dynamic_pressures_kpa = [0.0]
throttle_commands = [1.0]
atmosphere_exited = False


def moon_relative_state(spacecraft_radius, spacecraft_angle, elapsed_time):
    moon_angle = MOON_PHASE_AT_LAUNCH + MOON_MEAN_MOTION * elapsed_time
    spacecraft_x = spacecraft_radius * math.cos(spacecraft_angle)
    spacecraft_y = spacecraft_radius * math.sin(spacecraft_angle)
    moon_x = MOON_ORBIT_RADIUS * math.cos(moon_angle)
    moon_y = MOON_ORBIT_RADIUS * math.sin(moon_angle)
    delta_x = moon_x - spacecraft_x
    delta_y = moon_y - spacecraft_y
    distance = math.hypot(delta_x, delta_y)

    # Earth-centered differential acceleration: lunar attraction on the
    # spacecraft minus lunar attraction on Earth.
    moon_accel_x = MOON_MU * (
        delta_x / distance**3 - moon_x / MOON_ORBIT_RADIUS**3
    )
    moon_accel_y = MOON_MU * (
        delta_y / distance**3 - moon_y / MOON_ORBIT_RADIUS**3
    )
    radial_accel = (
        moon_accel_x * math.cos(spacecraft_angle)
        + moon_accel_y * math.sin(spacecraft_angle)
    )
    tangential_accel = (
        -moon_accel_x * math.sin(spacecraft_angle)
        + moon_accel_y * math.cos(spacecraft_angle)
    )
    return distance, radial_accel, tangential_accel


def pitch_at_altitude(altitude_m):
    for (lower_altitude, lower_pitch), (upper_altitude, upper_pitch) in zip(
        PITCH_SCHEDULE, PITCH_SCHEDULE[1:]
    ):
        if altitude_m <= upper_altitude:
            fraction = (altitude_m - lower_altitude) / (
                upper_altitude - lower_altitude
            )
            return lower_pitch + (upper_pitch - lower_pitch) * fraction
    return PITCH_SCHEDULE[-1][1]


def stage_throttle_at_altitude(stage_name, altitude_m):
    """Interpolate an operator-tunable throttle profile for each stage."""
    profile = STAGE_THROTTLE_PROFILES[stage_name]
    if altitude_m <= profile[0][0]:
        return profile[0][1]
    for (lower_altitude, lower_throttle), (
        upper_altitude,
        upper_throttle,
    ) in zip(profile, profile[1:]):
        if altitude_m <= upper_altitude:
            fraction = (altitude_m - lower_altitude) / (
                upper_altitude - lower_altitude
            )
            return lower_throttle + (
                upper_throttle - lower_throttle
            ) * fraction
    return profile[-1][1]


def monitor_turbopump(stage_name, fuel_flow_kg_s, dynamic_pressure_pa):
    """Illustrative pump telemetry and obstacle response."""
    spec = TURBOPUMP_SPECS[stage_name]
    stage = next(stage for stage in stages if stage[0] == stage_name)
    rated_flow = stage[3] / (stage[4] * G0)
    flow_fraction = fuel_flow_kg_s / rated_flow if rated_flow > 0 else 0.0
    pump_speed_fraction = min(flow_fraction, 1.25)
    if stage_name == "Stage 1":
        pump_speed_rpm = spec["hydrogen_rated_rpm"] * pump_speed_fraction
    else:
        pump_speed_rpm = spec["rated_rpm"] * pump_speed_fraction

    efficiency = None
    for propellant_name in ("hydrogen", "oxygen"):
        measurement = PUMP_EFFICIENCY_MEASUREMENTS[propellant_name]
        if (
            measurement["shaft_power_kw"] is not None
            and measurement["flow_kg_s"] is not None
            and measurement["density_kg_m3"] is not None
        ):
            shaft_power_w = measurement["shaft_power_kw"] * 1_000
            if shaft_power_w > 0:
                hydraulic_power_w = (
                    measurement["flow_kg_s"]
                    / measurement["density_kg_m3"]
                    * (
                        (7_037.0 if propellant_name == "hydrogen" else 4_793.0)
                        - (214.0 if propellant_name == "hydrogen" else 390.0)
                    )
                    * 6894.757
                )
                calculated_efficiency = hydraulic_power_w / shaft_power_w
                if 0.0 < calculated_efficiency <= 1.0:
                    measurement["efficiency"] = calculated_efficiency
    hydrogen_efficiency = PUMP_EFFICIENCY_MEASUREMENTS["hydrogen"]["efficiency"]
    oxygen_efficiency = PUMP_EFFICIENCY_MEASUREMENTS["oxygen"]["efficiency"]
    measured_efficiencies = [
        value
        for value in (hydrogen_efficiency, oxygen_efficiency)
        if value is not None
    ]
    if measured_efficiencies:
        efficiency = min(measured_efficiencies)

    throttle_command = 1.0
    alerts = []
    if dynamic_pressure_pa > MAX_DYNAMIC_PRESSURE_PA:
        throttle_command = min(throttle_command, 0.90)
        alerts.append("high dynamic pressure")
    if pump_speed_fraction > MAX_PUMP_SPEED_FRACTION:
        throttle_command = min(throttle_command, 0.95)
        alerts.append("pump overspeed")
    if 0.0 < pump_speed_fraction < MIN_PUMP_SPEED_FRACTION:
        alerts.append("pump below stable operating band")
    if efficiency is not None and efficiency < MIN_PUMP_EFFICIENCY:
        alerts.append("pump efficiency below 75% warning threshold")
    elif efficiency is not None and efficiency < TARGET_PUMP_EFFICIENCY:
        alerts.append("pump efficiency below 95% target")

    if alerts:
        status = "WATCH: " + "; ".join(alerts)
        if "pump overspeed" in alerts:
            status += "; throttle back"
        elif "high dynamic pressure" in alerts:
            status += "; throttle back through max-Q"
    else:
        status = "NOMINAL"
    return throttle_command, pump_speed_rpm, efficiency, status


moon_distance, _, _ = moon_relative_state(radius, position_angle, time)
moon_distances_km.append(moon_distance / 1_000)

while time < max_time and stage_index < len(stages):
    name, dry_mass, _, max_thrust, isp = stages[stage_index]

    # Include the payload and all unspent stages; spent stages are discarded.
    mass = payload_mass + sum(
        stages[i][1] + propellant[i]
        for i in range(stage_index, len(stages))
    )

    # Pitch is measured above the local horizon: 90 degrees is vertical.
    # Interpolate through altitude checkpoints; this is not active guidance.
    altitude = max(0.0, radius - EARTH_RADIUS)
    pitch_deg = pitch_at_altitude(altitude)
    pitch = math.radians(pitch_deg)

    thrust = min(max_thrust, mass * max_thrust_accel)
    # Exponential atmosphere; ignore air above 150 km.
    density = (
        AIR_DENSITY_AT_SEA_LEVEL * math.exp(-altitude / SCALE_HEIGHT)
        if altitude < 150_000
        else 0.0
    )

    speed = math.hypot(radial_speed, tangential_speed)
    dynamic_pressure_pa = 0.5 * density * speed**2
    desired_flow = thrust / (isp * G0)
    guardrail_throttle, _, _, _ = monitor_turbopump(
        name, desired_flow, dynamic_pressure_pa
    )
    scheduled_throttle = stage_throttle_at_altitude(name, altitude)
    throttle_command = min(scheduled_throttle, guardrail_throttle)

    thrust *= throttle_command
    requested_flow = thrust / (isp * G0)
    burned = min(propellant[stage_index], requested_flow * dt)
    actual_thrust = burned / dt * isp * G0
    actual_flow = burned / dt
    (
        guardrail_throttle,
        pump_speed_rpm,
        pump_efficiency,
        pump_status,
    ) = monitor_turbopump(name, actual_flow, dynamic_pressure_pa)
    throttle_command = min(scheduled_throttle, guardrail_throttle)

    drag_accel = 0.5 * density * speed**2 * DRAG_AREA / mass
    radial_fraction = radial_speed / speed if speed > 0 else 0.0
    tangential_fraction = tangential_speed / speed if speed > 0 else 0.0
    _, moon_accel_radial, moon_accel_tangential = moon_relative_state(
        radius, position_angle, time
    )

    # Physical acceleration components: thrust, drag, and gravity.
    accel_radial = (
        actual_thrust / mass * math.sin(pitch)
        - drag_accel * radial_fraction
        - EARTH_MU / radius**2
        + moon_accel_radial
    )
    accel_tangential = (
        actual_thrust / mass * math.cos(pitch)
        - drag_accel * tangential_fraction
        + moon_accel_tangential
    )
    net_acceleration = math.hypot(accel_radial, accel_tangential)

    # Polar-coordinate equations of motion.
    radial_speed += (accel_radial + tangential_speed**2 / radius) * dt
    tangential_speed += (
        accel_tangential - radial_speed * tangential_speed / radius
    ) * dt
    radius += radial_speed * dt
    position_angle += tangential_speed / radius * dt

    propellant[stage_index] -= burned
    stage_ended = False
    if propellant[stage_index] < 1e-6:
        propellant[stage_index] = 0.0
        ended_stage_name = name
        stage_index += 1
        stage_ended = True

    time += dt
    altitude = max(0.0, radius - EARTH_RADIUS)
    speed = math.hypot(radial_speed, tangential_speed)
    fuel_burned = initial_propellant - sum(propellant)

    times.append(time)
    altitudes_km.append(altitude / 1_000)
    speeds_mph.append(speed * 2.236936)
    horizontal_speeds_mph.append(tangential_speed * 2.236936)
    moon_distance, _, _ = moon_relative_state(radius, position_angle, time)
    moon_distances_km.append(moon_distance / 1_000)
    pitch_degrees_history.append(pitch_deg)
    fuel_burned_tonnes.append(fuel_burned / 1_000)
    fuel_flow_kg_s.append(burned / dt)
    thrust_accelerations.append(actual_thrust / mass)
    net_accelerations.append(net_acceleration)
    pump_speeds_rpm.append(pump_speed_rpm)
    pump_efficiencies.append(pump_efficiency)
    pump_statuses.append(pump_status)
    dynamic_pressures_kpa.append(dynamic_pressure_pa / 1_000)
    throttle_commands.append(throttle_command)

    if (
        not atmosphere_exited
        and altitude / 1_000 >= EARTH_ATMOSPHERE_EXIT_ALTITUDE_KM
    ):
        atmosphere_exited = True
        stage_events.append(
            (
                "Earth atmosphere exit",
                time,
                altitude / 1_000,
                speed * 2.236936,
            )
        )

    if round(time, 2) % 30.0 < dt:
        efficiency_text = (
            f"{pump_efficiency:.1%}"
            if pump_efficiency is not None
            else "N/A"
        )
        oxygen_rpm = 0.0
        if name == "Stage 1":
            h2_rated_rpm = TURBOPUMP_SPECS[name]["hydrogen_rated_rpm"]
            oxygen_rpm = (
                TURBOPUMP_SPECS[name]["oxygen_rated_rpm"]
                * pump_speed_rpm
                / h2_rated_rpm
            )
        print(
            f"t={time:6.1f}s  alt={altitude / 1000:8.1f}km  "
            f"{name}: pump={pump_speed_rpm:,.0f} rpm  "
            f"eff={efficiency_text}  "
            f"Q={dynamic_pressure_pa / 1000:.1f} kPa  "
            f"throttle={throttle_command:.0%}  {pump_status}"
        )
        if name == "Stage 1":
            print(
                f"  Hydrogen: {pump_speed_rpm:,.0f} rpm, "
                f"214 -> 7,037 PSIA | Oxygen: {oxygen_rpm:,.0f} rpm "
                f"(rated), 390 -> 4,793 PSIA"
            )

    if stage_ended:
        stage_events.append(
            (
                f"{ended_stage_name} burnout/separation",
                time,
                altitude / 1_000,
                speed * 2.236936,
            )
        )

    if radius <= EARTH_RADIUS:
        break

if radius <= EARTH_RADIUS:
    stage_events.append(("Ground impact in model", time, 0.0, speed * 2.236936))
elif stage_index == len(stages):
    stage_events.append(
        ("All modeled stages burned out", time, altitude / 1_000, speed * 2.236936)
    )
else:
    stage_events.append(
        ("Powered-flight time limit", time, altitude / 1_000, speed * 2.236936)
    )

# Translunar-injection (TLI) flyby burn is modeled as an impulsive
# tangential delta-v at the end of powered flight. This is a conceptual
# mission assist, not a real guidance solution.
tli_delta_v_mps = max(
    0.0,
    TARGET_TRANSLUNAR_FLYBY_SPEED_MPS
    - math.hypot(radial_speed, tangential_speed)
)
tangential_speed += tli_delta_v_mps
stage_events.append(
    (
        "Illustrative translunar-injection burn",
        time,
        (radius - EARTH_RADIUS) / 1_000,
        math.hypot(radial_speed, tangential_speed) * 2.236936,
    )
)

# Coast for up to five days after powered flight. A larger step is used
# during coast to keep this educational long-duration model manageable.
fuel_burned = initial_propellant - sum(propellant)
coast_dt = 5.0
coast_end_time = time + 5 * SECONDS_PER_DAY

coast_start_radius = radius
coast_start_radial_speed = radial_speed
coast_start_tangential_speed = tangential_speed
circular_speed_200km = math.sqrt(
    EARTH_MU / (EARTH_RADIUS + 200_000)
)
circular_speed_at_burnout = math.sqrt(EARTH_MU / coast_start_radius)
orbital_speed_squared = (
    coast_start_radial_speed**2 + coast_start_tangential_speed**2
)
specific_orbital_energy = (
    orbital_speed_squared / 2.0 - EARTH_MU / coast_start_radius
)
angular_momentum = coast_start_radius * coast_start_tangential_speed
eccentricity_squared = (
    1.0
    + 2.0
    * specific_orbital_energy
    * angular_momentum**2
    / EARTH_MU**2
)
eccentricity = math.sqrt(max(0.0, eccentricity_squared))
if specific_orbital_energy < 0.0:
    semi_major_axis = -EARTH_MU / (2.0 * specific_orbital_energy)
    perigee_radius = semi_major_axis * (1.0 - eccentricity)
    perigee_altitude_km = (perigee_radius - EARTH_RADIUS) / 1_000
    apogee_radius = semi_major_axis * (1.0 + eccentricity)
    apogee_altitude_km = (apogee_radius - EARTH_RADIUS) / 1_000
else:
    perigee_altitude_km = float("nan")
    apogee_altitude_km = float("nan")

print("\nOrbital-state check at powered-flight end:")
print(
    f"  Radial velocity: {coast_start_radial_speed:,.1f} m/s"
)
print(
    f"  Tangential velocity: {coast_start_tangential_speed:,.1f} m/s "
    f"({coast_start_tangential_speed * 2.236936:,.1f} mph)"
)
print(
    f"  Circular speed at this altitude: "
    f"{circular_speed_at_burnout:,.1f} m/s"
)
print(
    f"  Circular speed at 200 km: "
    f"{circular_speed_200km:,.1f} m/s "
    f"({circular_speed_200km * 2.236936:,.1f} mph)"
)
print(
    f"  Estimated tangential correction: "
    f"{circular_speed_at_burnout - coast_start_tangential_speed:,.1f} m/s "
    f"({(circular_speed_at_burnout - coast_start_tangential_speed) * 2.236936:,.1f} mph)"
)
if specific_orbital_energy < 0.0:
    print(
        f"  Elliptic coast estimate: perigee {perigee_altitude_km:,.1f} km, "
        f"apogee {apogee_altitude_km:,.1f} km"
    )
else:
    print("  Escape/unbound coast estimate: specific orbital energy is not negative")

print("\nIllustrative flyby mission:")
print(
    f"  Target translunar speed: "
    f"{TARGET_TRANSLUNAR_FLYBY_SPEED_MPS:,.0f} m/s "
    f"({TARGET_TRANSLUNAR_FLYBY_SPEED_MPS * 2.236936:,.0f} mph)"
)
print(f"  Added TLI delta-v: {tli_delta_v_mps:,.1f} m/s")

while time < coast_end_time and radius > EARTH_RADIUS:
    _, moon_accel_radial, moon_accel_tangential = moon_relative_state(
        radius, position_angle, time
    )
    accel_radial = (
        tangential_speed**2 / radius
        - EARTH_MU / radius**2
        + moon_accel_radial
    )
    accel_tangential = (
        -radial_speed * tangential_speed / radius
        + moon_accel_tangential
    )

    radial_speed += accel_radial * coast_dt
    tangential_speed += accel_tangential * coast_dt
    radius += radial_speed * coast_dt
    position_angle += tangential_speed / radius * coast_dt
    time += coast_dt

    altitude = max(0.0, radius - EARTH_RADIUS)
    speed = math.hypot(radial_speed, tangential_speed)
    moon_distance, _, _ = moon_relative_state(radius, position_angle, time)

    times.append(time)
    altitudes_km.append(altitude / 1000)
    speeds_mph.append(speed * 2.236936)
    horizontal_speeds_mph.append(tangential_speed * 2.236936)
    moon_distances_km.append(moon_distance / 1_000)
    pitch_degrees_history.append(float("nan"))
    fuel_burned_tonnes.append(fuel_burned / 1000)
    fuel_flow_kg_s.append(0.0)
    thrust_accelerations.append(0.0)
    net_accelerations.append(math.hypot(accel_radial, accel_tangential))
    pump_speeds_rpm.append(0.0)
    pump_efficiencies.append(None)
    pump_statuses.append("COAST")
    dynamic_pressures_kpa.append(0.0)
    throttle_commands.append(0.0)

    if radius <= EARTH_RADIUS and (
        not stage_events or stage_events[-1][0] != "Ground impact in model"
    ):
        stage_events.append(
            ("Ground impact in model", time, 0.0, speed * 2.236936)
        )

orbital_speed_200km_mph = (
    math.sqrt(EARTH_MU / (EARTH_RADIUS + 200_000)) * 2.236936
)
times_hours = [elapsed_time / SECONDS_PER_HOUR for elapsed_time in times]

print("\nIllustrative flight-plan obstacle and response plan:")
print(
    "  Max-Q: slow the throttle command toward 90% if dynamic pressure "
    "exceeds 35 kPa."
)
print(
    "  Pump overspeed: throttle back toward 95%; investigate inlet "
    "pressure, cavitation margin, and valve position."
)
print(
    "  Pump underspeed/low efficiency: maintain the pump above the "
    "stable band and compare inlet pressure, shaft vibration, and "
    "actual-versus-commanded flow."
)
print(
    "  Pump efficiency: no value is assumed; efficiency below 75% is "
    "displayed as a warning only after shaft-power and flow measurements "
    "are entered."
)
print(
    "  Performance goal: 95% measured efficiency. This is a tuning target, "
    "not a claim that the supplied hardware has achieved it."
)
print(
    "  Ground impact/trajectory departure: abandon the powered profile; "
    "an emergency or range-safety abort requires a separately certified "
    "guidance and flight-safety system."
)
print(
    "  Stage separation: use only after throttle, pump shutdown, "
    "continuation of safe coast, and separation-system confirmation."
)
print(
    "  Stage throttle profiles: Stage 1 and Stage 2 normally hold 100%; "
    "only dynamic-pressure or pump-over-speed guardrails can reduce "
    "throttle. Rated pump flow is the maximum-efficiency operating point."
)

fig, axes = plt.subplots(9, 1, figsize=(11, 24), sharex=True)

axes[0].plot(times_hours, altitudes_km, color="teal")
axes[0].axhline(200, color="gray", linestyle="--", label="200 km")
axes[0].set_ylabel("Altitude (km)")
axes[0].legend()
axes[0].grid(True, alpha=0.3)

axes[1].plot(times_hours, speeds_mph, label="Total speed", color="navy")
axes[1].plot(
    times_hours,
    horizontal_speeds_mph,
    label="Horizontal speed",
    color="royalblue",
)
axes[1].axhline(6_169, color="orange", linestyle="--", label="6,169 mph")
axes[1].axhline(
    orbital_speed_200km_mph,
    color="green",
    linestyle=":",
    label=f"200 km circular orbit: {orbital_speed_200km_mph:,.0f} mph",
)
axes[1].set_ylabel("Speed (mph)")
axes[1].legend()
axes[1].grid(True, alpha=0.3)

axes[2].plot(times_hours, fuel_burned_tonnes, color="darkorange")
axes[2].set_ylabel("Fuel burned (tonnes)")
axes[2].grid(True, alpha=0.3)

axes[3].plot(times_hours, fuel_flow_kg_s, color="firebrick")
axes[3].set_ylabel("Fuel flow (kg/s)")
axes[3].grid(True, alpha=0.3)

axes[4].plot(
    times_hours,
    [acceleration / G0 for acceleration in thrust_accelerations],
    label="Thrust acceleration",
    color="darkorange",
)
axes[4].plot(
    times_hours,
    [acceleration / G0 for acceleration in net_accelerations],
    label="Net acceleration magnitude",
    color="purple",
)
axes[4].set_ylabel("Acceleration (g)")
axes[4].set_xlabel("Time after liftoff (hours)")
axes[4].legend()
axes[4].grid(True, alpha=0.3)

axes[5].plot(times_hours, moon_distances_km, color="darkviolet")
axes[5].axhline(
    MOON_RADIUS / 1_000,
    color="gray",
    linestyle="--",
    label="Moon mean radius",
)
axes[5].set_ylabel("Distance to Moon\ncenter (km)")
axes[5].set_xlabel("Time after liftoff (hours)")
axes[5].legend()
axes[5].grid(True, alpha=0.3)

axes[6].plot(
    times_hours,
    pitch_degrees_history,
    color="saddlebrown",
    label="Commanded pitch while engines burn",
)
axes[6].set_ylabel("Pitch above\nlocal horizon (°)")
axes[6].set_xlabel("Time after liftoff (hours)")
axes[6].set_ylim(0, 95)
axes[6].legend()
axes[6].grid(True, alpha=0.3)

axes[7].plot(
    times_hours,
    pump_speeds_rpm,
    color="crimson",
    label="Estimated turbopump speed",
)
axes[7].set_ylabel("Pump speed (rpm)")
axes[7].legend()
axes[7].grid(True, alpha=0.3)

pump_efficiency_axis = axes[7].twinx()
pump_efficiency_axis.plot(
    times_hours,
    [
        efficiency * 100 if efficiency is not None else float("nan")
        for efficiency in pump_efficiencies
    ],
    color="seagreen",
    label="Measured efficiency",
)
pump_efficiency_axis.set_ylabel("Efficiency (%)")
pump_efficiency_axis.axhline(
    TARGET_PUMP_EFFICIENCY * 100,
    color="goldenrod",
    linestyle="--",
    label="95% efficiency target",
)

axes[8].plot(
    times_hours,
    dynamic_pressures_kpa,
    color="indigo",
    label="Dynamic pressure",
)
axes[8].axhline(
    MAX_DYNAMIC_PRESSURE_PA / 1000,
    color="gray",
    linestyle="--",
    label="Illustrative max-Q limit",
)
axes[8].set_ylabel("Dynamic pressure (kPa)")
axes[8].set_xlabel("Time after liftoff (hours)")
axes[8].legend()
axes[8].grid(True, alpha=0.3)

for event_name, event_time, event_altitude, event_speed in stage_events:
    for axis in axes:
        event_x = event_time / SECONDS_PER_HOUR
        axis.axvline(event_x, color="gray", linestyle=":", alpha=0.5)
    axes[0].annotate(
        event_name,
        xy=(event_x, event_altitude),
        xytext=(5, 8),
        textcoords="offset points",
        rotation=20,
        fontsize=8,
    )

fig.suptitle(
    "Educational Eastward Equatorial Ascent and Earth–Moon Model "
    "— Illustrative, Not a Flight Prediction"
)
fig.tight_layout()
closest_approach_km = min(moon_distances_km)
closest_approach_hours = times_hours[moon_distances_km.index(closest_approach_km)]
print(
    f"Equatorial eastward rotational speed included: "
    f"{EARTH_ROTATION_RAD_S * EARTH_RADIUS:.1f} m/s"
)
print(
    f"Assumed Moon phase at launch: "
    f"{MOON_PHASE_AT_LAUNCH_DEG:.1f} degrees"
)
print(f"Simulated maximum altitude: {max(altitudes_km):,.1f} km")
maximum_total_speed_mph = max(speeds_mph)
maximum_horizontal_speed_mph = max(horizontal_speeds_mph)
speed_gap_mph = TARGET_SPEED_MPH - maximum_horizontal_speed_mph
print(
    f"Maximum modeled total speed: {maximum_total_speed_mph:,.1f} mph"
)
print(
    f"Maximum modeled horizontal speed: "
    f"{maximum_horizontal_speed_mph:,.1f} mph"
)
if speed_gap_mph <= 0:
    print("17,500 mph horizontal-speed target: MET")
else:
    print(
        f"17,500 mph horizontal-speed target: "
        f"{speed_gap_mph:,.1f} mph short"
    )
print(
    f"Closest modeled Moon-center distance: {closest_approach_km:,.1f} km "
    f"at {closest_approach_hours:.2f} hours"
)
FLYBY_TARGET_DISTANCE_KM = MOON_RADIUS / 1_000 + 100_000
if closest_approach_km <= FLYBY_TARGET_DISTANCE_KM:
    print(
        f"Moon flyby intercept criterion: MET "
        f"(within {FLYBY_TARGET_DISTANCE_KM:,.0f} km)"
    )
else:
    print(
        f"Moon flyby intercept criterion: NOT MET "
        f"(minimum {closest_approach_km:,.0f} km vs "
        f"{FLYBY_TARGET_DISTANCE_KM:,.0f} km target)"
    )
print("Modeled events:")
for event_name, event_time, event_altitude, event_speed in stage_events:
    print(
        f"  {event_name}: t={event_time:.1f} s, "
        f"altitude={event_altitude:.1f} km, speed={event_speed:,.1f} mph"
    )
print("\nApollo 11 historical reference (not simulated by this vehicle):")
print(
    "  Initial Earth orbit: "
    f"{APOLLO_11_EARTH_ORBIT_ALTITUDES_KM[0]:.1f} x "
    f"{APOLLO_11_EARTH_ORBIT_ALTITUDES_KM[1]:.1f} km "
    "(NASA reports 114 x 116 miles)"
)
print(
    "  S-IVB translunar-injection burn: starts about "
    f"{APOLLO_11_TLI_START_SECONDS / SECONDS_PER_HOUR:.2f} hours after launch; "
    f"duration {APOLLO_11_TLI_DURATION_SECONDS / 60:.2f} minutes"
)
print(
    "  Lunar-orbit-insertion burn: about "
    f"{APOLLO_11_LOI_TIME_SECONDS / SECONDS_PER_HOUR:.2f} hours after launch; "
    f"duration {APOLLO_11_LOI_DURATION_SECONDS:.1f} s"
)
flight_days, flight_remainder = divmod(
    APOLLO_11_FLIGHT_DURATION_SECONDS, SECONDS_PER_DAY
)
flight_hours, flight_remainder = divmod(flight_remainder, SECONDS_PER_HOUR)
flight_minutes, flight_seconds = divmod(flight_remainder, 60)
print(
    f"  Total mission duration: {flight_days:.0f} days, "
    f"{flight_hours:02.0f}:{flight_minutes:02.0f}:{flight_seconds:02.0f}"
)
print(f"  Source: {APOLLO_11_REFERENCE_SOURCE}")
print(
    "  This run's stages and trajectory are hypothetical; matching these "
    "historical checkpoints requires a separate Apollo vehicle model."
)
stage1_burnout = next(
    (event for event in stage_events if event[0] == "Stage 1 burnout/separation"),
    None,
)
if stage1_burnout is not None:
    _, burn_time, burn_altitude, burn_speed = stage1_burnout
    print(
        f"Stage 1 simulated burnout: {burn_time:.1f} s, "
        f"{burn_altitude:.1f} km, {burn_speed:,.1f} mph"
    )
plt.show()

