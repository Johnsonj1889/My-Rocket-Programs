"""Rocket Flight Sim — quick guide.

Run in PowerShell:
    py -m pip install matplotlib   # once, if Matplotlib is missing
    py "my rocket flight calcs.py"

DIRECT LINE GUIDE (in VS Code, press Ctrl+G and enter a line number):
TARGET_STAGE1_*: settings 43-44; estimate calculations/printed output 139-166 only.
ORBIT_REFERENCE_ALTITUDE_KM: setting 47; chart/output/animation at 568-608, 715, 829 (display only).
INITIAL_PITCH_DEG: setting 50; initial history sample 206 only.
PITCH_SCHEDULE: settings 55-69; interpolation 217-226, called in ascent at 295.
Pitch acceleration and powered position/velocity updates: 329-356.
MAX_DYNAMIC_PRESSURE_PA: setting 72; throttle guardrail 308-320, chart 658.
STAGE_THROTTLE_PROFILES: settings 78-99; interpolation helper 229, applied at 311-317.
stages: settings 101-106; initial mass 127 and stage selection/separation 283-381.
payload_mass: setting 109; initial/loop mass calculations 127, 287.
max_thrust_accel: setting 113; thrust cap 298.
dt: setting 116; fuel burn and integration updates 316-356.
max_time: setting 119; powered-flight loop limit 283.
The model is 2D and educational, not real flight guidance.
"""

import math
from bisect import bisect_left

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle

# Constants
G0 = 9.80665
SECONDS_PER_HOUR = 3600.0
EARTH_MU = 3.986004418e14
EARTH_RADIUS = 6_371_000.0
EARTH_ROTATION_RAD_S = 7.292115e-5
EARTH_ATMOSPHERE_EXIT_ALTITUDE_KM = 100.0
AIR_DENSITY_AT_SEA_LEVEL = 1.225
SCALE_HEIGHT = 8_500.0
DRAG_AREA = 10.0  # Cd * reference area, illustrative
# >>> BEGINNER SETTINGS TO EXPERIMENT WITH (toy model only) >>>
# Affects: `target_stage1_propellant` and `target_stage1_initial_thrust`, which
# are printed estimates only. These values are not used in the flight loop.
TARGET_STAGE1_BURN_SECONDS = 300.0
TARGET_STAGE1_TWR = 1.26
# Affects (display only): `orbital_speed_reference_mph`, the 200 km chart
# lines, and the orbit circle in the animation. Not the trajectory.
ORBIT_REFERENCE_ALTITUDE_KM = 200.0
# Affects: the first point in `pitch_degrees_history` only. Powered pitch
# comes from `PITCH_SCHEDULE`.
INITIAL_PITCH_DEG = 90.0
# Pairs are (altitude in metres, pitch degrees above the horizon).
# Affects: `pitch_at_altitude` -> `pitch_deg`/`pitch` ->
# `accel_radial`/`accel_tangential`; this changes the path, orbit check,
# charts, and animation.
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

# Affects: `guardrail_throttle` and then `throttle_command` in the powered
# loop; above this threshold they cap thrust at 90%. Also moves the chart line.
MAX_DYNAMIC_PRESSURE_PA = 35_000.0
# Pairs are (altitude in metres, throttle fraction); 1.0 means 100%.
# Affects: `stage_throttle_at_altitude` -> `scheduled_throttle` ->
# `throttle_command`, which changes `thrust`, `burned`, stage timing, and path.
# The effects appear in the terminal results, charts, and animation.
# Names must match the stage names in `stages` below.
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

# Hypothetical stage values only. Tuple order:
# (name, dry mass kg, propellant kg, maximum thrust N, specific impulse seconds)
# Affects: `initial_mass`/TWR and powered-loop `mass`, `max_thrust`, `isp`, and
# `propellant`; this changes fuel burn, separation times, and the path/results.
stages = [
    # Rated maximum thrust; the simulation also applies max_thrust_accel as a cap.
    ("Stage 1", 125_000, 2_000_000, 60_000_000, 300),
    ("Stage 2", 65_000, 610_000, 12_000_000, 370),
    ("Stage 3", 50_000, 500_000, 10_000_000, 450),
]
# Affects: `initial_mass` and powered-loop `mass`; this changes TWR,
# acceleration, and the orbit result.
payload_mass = 100_000

# Affects: the `thrust = min(...)` cap in the powered loop, changing `burned`,
# `actual_thrust`, fuel flow, and the path.
max_thrust_accel =30.0
# Affects: each powered-loop position/velocity/fuel update; smaller steps take
# longer but can change numerical accuracy and recorded event times.
dt = 0.25
# Affects: `while time < max_time`; if time runs out with stages still burning,
# the terminal output records "Powered-flight time limit."
max_time = 900.0
# <<< END BEGINNER SETTINGS >>>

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
# tangential speed includes Earth's rotation.
radius = EARTH_RADIUS
radial_speed = 0.0
tangential_speed = EARTH_ROTATION_RAD_S * EARTH_RADIUS
position_angle = 0.0
time = 0.0

times = [time]
altitudes_km = [0.0]
x_positions_km = [EARTH_RADIUS / 1_000]
y_positions_km = [0.0]
phase_history = ["Prelaunch"]
initial_speed_mph = tangential_speed * 2.236936
speeds_mph = [initial_speed_mph]
horizontal_speeds_mph = [initial_speed_mph]
pitch_degrees_history = [INITIAL_PITCH_DEG]
fuel_burned_tonnes = [0.0]
fuel_flow_kg_s = [0.0]
thrust_accelerations = [0.0]
net_accelerations = [0.0]
stage_events = []
dynamic_pressures_kpa = [0.0]
throttle_commands = [1.0]
atmosphere_exited = False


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


def two_body_derivative(state):
    x, y, velocity_x, velocity_y = state
    distance = math.hypot(x, y)
    return (
        velocity_x,
        velocity_y,
        -EARTH_MU * x / distance**3,
        -EARTH_MU * y / distance**3,
    )


def rk4_step(state, step):
    first = two_body_derivative(state)
    second_state = tuple(
        value + step * derivative / 2
        for value, derivative in zip(state, first)
    )
    second = two_body_derivative(second_state)
    third_state = tuple(
        value + step * derivative / 2
        for value, derivative in zip(state, second)
    )
    third = two_body_derivative(third_state)
    fourth_state = tuple(
        value + step * derivative
        for value, derivative in zip(state, third)
    )
    fourth = two_body_derivative(fourth_state)
    return tuple(
        value
        + step * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        for value, k1, k2, k3, k4 in zip(state, first, second, third, fourth)
    )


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
    guardrail_throttle = (
        0.90 if dynamic_pressure_pa > MAX_DYNAMIC_PRESSURE_PA else 1.0
    )
    scheduled_throttle = stage_throttle_at_altitude(name, altitude)
    throttle_command = min(scheduled_throttle, guardrail_throttle)

    thrust *= throttle_command
    requested_flow = thrust / (isp * G0)
    burned = min(propellant[stage_index], requested_flow * dt)
    actual_thrust = burned / dt * isp * G0
    max_q_status = (
        "WATCH: high dynamic pressure"
        if dynamic_pressure_pa > MAX_DYNAMIC_PRESSURE_PA
        else "NOMINAL"
    )

    drag_accel = 0.5 * density * speed**2 * DRAG_AREA / mass
    radial_fraction = radial_speed / speed if speed > 0 else 0.0
    tangential_fraction = tangential_speed / speed if speed > 0 else 0.0

    # Physical acceleration components: thrust, drag, and gravity.
    accel_radial = (
        actual_thrust / mass * math.sin(pitch)
        - drag_accel * radial_fraction
        - EARTH_MU / radius**2
    )
    accel_tangential = (
        actual_thrust / mass * math.cos(pitch)
        - drag_accel * tangential_fraction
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
    x_positions_km.append(radius * math.cos(position_angle) / 1_000)
    y_positions_km.append(radius * math.sin(position_angle) / 1_000)
    phase_history.append(name)
    speeds_mph.append(speed * 2.236936)
    horizontal_speeds_mph.append(tangential_speed * 2.236936)
    pitch_degrees_history.append(pitch_deg)
    fuel_burned_tonnes.append(fuel_burned / 1_000)
    fuel_flow_kg_s.append(burned / dt)
    thrust_accelerations.append(actual_thrust / mass)
    net_accelerations.append(net_acceleration)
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
        print(
            f"t={time:6.1f}s  alt={altitude / 1000:8.1f}km  {name}  "
            f"speed={speed * 2.236936:,.0f} mph  "
            f"Q={dynamic_pressure_pa / 1000:.1f} kPa  "
            f"throttle={throttle_command:.0%}  {max_q_status}"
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

# Coast after powered flight using only Earth's gravity. This is an
# educational two-body approximation, not a flight prediction.
fuel_burned = initial_propellant - sum(propellant)
coast_dt = 5.0

coast_start_radius = radius
coast_start_radial_speed = radial_speed
coast_start_tangential_speed = tangential_speed
powered_flight_end_time = time
powered_flight_end_altitude_km = (radius - EARTH_RADIUS) / 1_000
powered_flight_end_speed_mph = (
    math.hypot(radial_speed, tangential_speed) * 2.236936
)
coast_start_index = len(altitudes_km) - 1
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

if specific_orbital_energy < 0.0:
    orbital_period_seconds = (
        2.0 * math.pi * math.sqrt(semi_major_axis**3 / EARTH_MU)
    )
    coast_end_time = time + 2.0 * orbital_period_seconds
else:
    orbital_period_seconds = float("nan")
    coast_end_time = time + 6.0 * SECONDS_PER_HOUR

print("\nOrbital-state check at powered-flight end:")
print(
    f"  Radial velocity: {coast_start_radial_speed:,.1f} m/s"
)
print(
    f"  Tangential velocity: {coast_start_tangential_speed:,.1f} m/s "
    f"({coast_start_tangential_speed * 2.236936:,.1f} mph)"
)
if specific_orbital_energy < 0.0:
    print(
        f"  Bound orbit estimate: perigee {perigee_altitude_km:,.1f} km, "
        f"apogee {apogee_altitude_km:,.1f} km, "
        f"period {orbital_period_seconds / SECONDS_PER_HOUR:.2f} hours"
    )
else:
    print("  No bound orbit: specific orbital energy is not negative.")

cos_angle = math.cos(position_angle)
sin_angle = math.sin(position_angle)
coast_state = (
    radius * cos_angle,
    radius * sin_angle,
    radial_speed * cos_angle - tangential_speed * sin_angle,
    radial_speed * sin_angle + tangential_speed * cos_angle,
)

while time < coast_end_time and radius > EARTH_RADIUS:
    coast_state = rk4_step(coast_state, coast_dt)
    position_x, position_y, velocity_x, velocity_y = coast_state
    radius = math.hypot(position_x, position_y)
    position_angle = math.atan2(position_y, position_x)
    radial_speed = (
        position_x * velocity_x + position_y * velocity_y
    ) / radius
    tangential_speed = (
        position_x * velocity_y - position_y * velocity_x
    ) / radius
    time += coast_dt

    altitude = max(0.0, radius - EARTH_RADIUS)
    speed = math.hypot(radial_speed, tangential_speed)

    times.append(time)
    altitudes_km.append(altitude / 1000)
    x_positions_km.append(position_x / 1_000)
    y_positions_km.append(position_y / 1_000)
    phase_history.append("Coast")
    speeds_mph.append(speed * 2.236936)
    horizontal_speeds_mph.append(tangential_speed * 2.236936)
    pitch_degrees_history.append(float("nan"))
    fuel_burned_tonnes.append(fuel_burned / 1000)
    fuel_flow_kg_s.append(0.0)
    thrust_accelerations.append(0.0)
    net_accelerations.append(EARTH_MU / radius**2)
    dynamic_pressures_kpa.append(0.0)
    throttle_commands.append(0.0)

    if radius <= EARTH_RADIUS and (
        not stage_events or stage_events[-1][0] != "Ground impact in model"
    ):
        stage_events.append(
            ("Ground impact in model", time, 0.0, speed * 2.236936)
        )

coast_altitudes_km = altitudes_km[coast_start_index:]
minimum_coast_altitude_km = min(coast_altitudes_km)
maximum_coast_altitude_km = max(coast_altitudes_km)
coast_completed = time >= coast_end_time
orbit_achieved = (
    specific_orbital_energy < 0.0
    and perigee_altitude_km >= EARTH_ATMOSPHERE_EXIT_ALTITUDE_KM
    and minimum_coast_altitude_km >= EARTH_ATMOSPHERE_EXIT_ALTITUDE_KM
    and coast_completed
)
print(
    f"  Simulated coast altitude range: {minimum_coast_altitude_km:,.1f} "
    f"to {maximum_coast_altitude_km:,.1f} km"
)
if orbit_achieved:
    print(
        "  Orbit result: SUCCESS in this simplified model "
        "(two complete coast periods remain above the atmosphere)."
    )
    stage_events.append(
        (
            "Bound orbit achieved",
            powered_flight_end_time,
            powered_flight_end_altitude_km,
            powered_flight_end_speed_mph,
        )
    )
else:
    print(
        "  Orbit result: NOT ACHIEVED in this simplified model "
        "(the path is unbound, intersects the atmosphere, or fails to "
        "complete two coast periods)."
    )

orbital_speed_reference_mph = (
    math.sqrt(
        EARTH_MU
        / (EARTH_RADIUS + ORBIT_REFERENCE_ALTITUDE_KM * 1_000)
    )
    * 2.236936
)
times_hours = [elapsed_time / SECONDS_PER_HOUR for elapsed_time in times]

fig, axes = plt.subplots(7, 1, figsize=(11, 20), sharex=True)

axes[0].plot(times_hours, altitudes_km, color="teal")
axes[0].axhline(
    EARTH_ATMOSPHERE_EXIT_ALTITUDE_KM,
    color="gray",
    linestyle=":",
    label="Atmosphere exit reference",
)
axes[0].axhline(
    ORBIT_REFERENCE_ALTITUDE_KM,
    color="black",
    linestyle="--",
    label="200 km altitude reference",
)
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
axes[1].axhline(
    orbital_speed_reference_mph,
    color="green",
    linestyle=":",
    label=(
        f"Circular speed at {ORBIT_REFERENCE_ALTITUDE_KM:.0f} km: "
        f"{orbital_speed_reference_mph:,.0f} mph"
    ),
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

axes[5].plot(
    times_hours,
    pitch_degrees_history,
    color="saddlebrown",
    label="Commanded pitch while engines burn",
)
axes[5].set_ylabel("Pitch above\nlocal horizon (°)")
axes[5].set_ylim(0, 95)
axes[5].legend()
axes[5].grid(True, alpha=0.3)

axes[6].plot(
    times_hours,
    dynamic_pressures_kpa,
    color="indigo",
    label="Dynamic pressure",
)
axes[6].axhline(
    MAX_DYNAMIC_PRESSURE_PA / 1000,
    color="gray",
    linestyle="--",
    label="Illustrative max-Q limit",
)
axes[6].set_ylabel("Dynamic pressure (kPa)")
axes[6].set_xlabel("Time after liftoff (hours)")
axes[6].legend()
axes[6].grid(True, alpha=0.3)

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
    "Educational Earth-Orbit Ascent Model — Illustrative, Not a Flight Prediction"
)
fig.tight_layout()
time_cursor_lines = [
    axis.axvline(times_hours[0], color="crimson", alpha=0.45, linewidth=1)
    for axis in axes
]

trajectory_figure, trajectory_axes = plt.subplots(figsize=(8, 8))
earth_radius_km = EARTH_RADIUS / 1_000
trajectory_axes.add_patch(
    Circle(
        (0.0, 0.0),
        earth_radius_km,
        facecolor="cornflowerblue",
        edgecolor="navy",
        label="Earth",
    )
)
trajectory_axes.add_patch(
    Circle(
        (0.0, 0.0),
        earth_radius_km + EARTH_ATMOSPHERE_EXIT_ALTITUDE_KM,
        fill=False,
        linestyle=":",
        edgecolor="gray",
        label="100 km atmosphere reference",
    )
)
trajectory_axes.add_patch(
    Circle(
        (0.0, 0.0),
        earth_radius_km + ORBIT_REFERENCE_ALTITUDE_KM,
        fill=False,
        linestyle="--",
        edgecolor="green",
        label="200 km altitude reference",
    )
)
trajectory_axes.plot(
    x_positions_km,
    y_positions_km,
    color="lightgray",
    linewidth=1,
    label="Complete simulated path",
)
trajectory_path, = trajectory_axes.plot(
    [],
    [],
    color="crimson",
    linewidth=1.5,
    label="Flight progress",
)
rocket_marker, = trajectory_axes.plot(
    [],
    [],
    marker="^",
    color="darkred",
    markersize=9,
    linestyle="None",
    label="Rocket",
)
event_indices = [
    min(bisect_left(times, event_time), len(times) - 1)
    for _, event_time, _, _ in stage_events
]
trajectory_axes.scatter(
    [x_positions_km[index] for index in event_indices],
    [y_positions_km[index] for index in event_indices],
    marker="x",
    color="black",
    label="Modeled events",
)
flight_readout = trajectory_axes.text(
    0.02,
    0.98,
    "",
    transform=trajectory_axes.transAxes,
    va="top",
)
max_trajectory_radius_km = max(
    math.hypot(x, y)
    for x, y in zip(x_positions_km, y_positions_km)
)
trajectory_limit_km = max_trajectory_radius_km * 1.08
trajectory_axes.set_xlim(-trajectory_limit_km, trajectory_limit_km)
trajectory_axes.set_ylim(-trajectory_limit_km, trajectory_limit_km)
trajectory_axes.set_aspect("equal", adjustable="box")
trajectory_axes.set_xlabel("Earth-centered x (km)")
trajectory_axes.set_ylabel("Earth-centered y (km)")
trajectory_axes.set_title("2D equatorial-plane flight view")
trajectory_axes.grid(True, alpha=0.25)
trajectory_axes.legend(loc="upper right")

animation_frame_stride = max(1, len(times) // 800)
animation_frame_indices = list(range(0, len(times), animation_frame_stride))
if animation_frame_indices[-1] != len(times) - 1:
    animation_frame_indices.append(len(times) - 1)


def update_trajectory(frame_number):
    sample_index = animation_frame_indices[frame_number]
    path_x = x_positions_km[: sample_index + 1 : animation_frame_stride]
    path_y = y_positions_km[: sample_index + 1 : animation_frame_stride]
    if sample_index % animation_frame_stride:
        path_x.append(x_positions_km[sample_index])
        path_y.append(y_positions_km[sample_index])
    trajectory_path.set_data(path_x, path_y)
    rocket_marker.set_data(
        [x_positions_km[sample_index]],
        [y_positions_km[sample_index]],
    )
    flight_readout.set_text(
        f"{phase_history[sample_index]}\n"
        f"t = {times[sample_index]:,.0f} s\n"
        f"altitude = {altitudes_km[sample_index]:,.1f} km"
    )
    current_time_hours = times[sample_index] / SECONDS_PER_HOUR
    for cursor_line in time_cursor_lines:
        cursor_line.set_xdata([current_time_hours, current_time_hours])
    return trajectory_path, rocket_marker, flight_readout, *time_cursor_lines


flight_animation = FuncAnimation(
    trajectory_figure,
    update_trajectory,
    frames=len(animation_frame_indices),
    interval=20,
    repeat=False,
)

print(
    f"Equatorial eastward rotational speed included: "
    f"{EARTH_ROTATION_RAD_S * EARTH_RADIUS:.1f} m/s"
)
print(f"Simulated maximum altitude: {max(altitudes_km):,.1f} km")
maximum_total_speed_mph = max(speeds_mph)
maximum_horizontal_speed_mph = max(horizontal_speeds_mph)
print(
    f"Maximum modeled total speed: {maximum_total_speed_mph:,.1f} mph"
)
print(
    f"Maximum modeled horizontal speed: "
    f"{maximum_horizontal_speed_mph:,.1f} mph"
)
print(
    f"Circular speed at {ORBIT_REFERENCE_ALTITUDE_KM:.0f} km reference: "
    f"{orbital_speed_reference_mph:,.1f} mph"
)
print("Modeled events:")
for event_name, event_time, event_altitude, event_speed in stage_events:
    print(
        f"  {event_name}: t={event_time:.1f} s, "
        f"altitude={event_altitude:.1f} km, speed={event_speed:,.1f} mph"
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

