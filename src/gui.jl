# Interactive live monitor and CSV recorder for the `whirl-rig` experiment.
# julia --project=. -e 'using Pkg; Pkg.instantiate()'
# julia --project=. src/gui.jl --demo

using Dates
using FFTW: rfft
using GLMakie
import HelicDAQ
using HelicDAQ: configure_stream!, start_stream!, stop_stream!
using Printf

include(joinpath(@__DIR__, "motor_control.jl"))
using .WhirlMotorControl

const DEFAULT_HOST = "192.168.1.238"
const WHIRL_SOURCES = (
    :pitch,
    :yaw,
    :adc0,
    :rpm,
    :rpm_target_used,
    :ctrl_saturated,
    :esc_throttle,
)
const DEFAULT_SAMPLE_RATE = 2_000.0
const MAX_PLOT_POINTS = 2_000
# Keep the live display at 40 Hz.  This is safe because plot/status updates
# below suppress unchanged Observable and axis-limit notifications instead of
# forcing a full GLMakie redraw for every field on every tick.
const PLOT_REFRESH_SECONDS = 0.025
const GUI_RENDER_FRAMERATE = 60.0
const SUMMARY_REFRESH_SECONDS = 0.1
const CAPTURE_FLUSH_SECONDS = 1.0
const CAPTURE_DIRECTORY = "/Users/yidongqiu/Desktop/code/julia/whirl-flutter-rig/captures"
const MOTOR_CAPTURE_HEADER =
    "time_s,sample_index,pitch_deg,yaw_deg,rpm,rpm_target,esc_throttle,ctrl_saturated"
const SERVO_CAPTURE_HEADER = MOTOR_CAPTURE_HEADER *
    ",servo1_angle_deg,servo2_angle_deg,servo_target_deg,servo_temperature_c,servo_voltage_v,servo_state"
const WIND_MOTOR_CAPTURE_HEADER =
    "time_s,sample_index,pitch_deg,yaw_deg,wind_speed_mps,rpm,rpm_target,esc_throttle,ctrl_saturated"
const WIND_SERVO_CAPTURE_HEADER = WIND_MOTOR_CAPTURE_HEADER *
    ",servo1_angle_deg,servo2_angle_deg,servo_target_deg,servo_temperature_c,servo_voltage_v,servo_state"
const DIAGNOSTIC_WIND_MOTOR_CAPTURE_HEADER =
    "time_s,sample_index,pitch_deg,yaw_deg,adc0_voltage,wind_valid,wind_speed_mps,rpm,rpm_target,esc_throttle,ctrl_saturated"
const CAPTURE_HEADER = DIAGNOSTIC_WIND_MOTOR_CAPTURE_HEADER *
    ",servo1_angle_deg,servo2_angle_deg,servo_target_deg,servo_temperature_c,servo_voltage_v,servo_state"
const STREAM_TIMEOUT_SECONDS = 5.0
const MAX_STREAM_RESTARTS = 3
const CONTROL_STATE_POLL_SECONDS = 0.5
const ANGLE_MARGIN_DEGREES = 10.0f0
const ORBIT_MINIMUM_EXTENT_DEGREES = 1.0
const ORBIT_MARGIN_FRACTION = 0.1
const FFT_WINDOW_SECONDS = 10.0
const FFT_REFRESH_SECONDS = 0.25
const FFT_MAX_FREQUENCY_HZ = 200.0
const FFT_MINIMUM_AMPLITUDE_DEGREES = 0.1
const RPM_MARGIN = 1_000.0
const MOTOR_COMMAND_INTERVAL_SECONDS = 0.05
const SERVO_COMMAND_INTERVAL_SECONDS = 0.05
const SERVO_STEP_DEGREES = 0.5f0
const SERVO_MIN_OFFSET_DEGREES = -100.0f0
const SERVO_MAX_OFFSET_DEGREES = 100.0f0
const SERVO_STATE_1_ONLINE = UInt32(1 << 0)
const SERVO_STATE_1_TORQUE_ENABLED = UInt32(1 << 1)
const SERVO_STATE_2_ONLINE = UInt32(1 << 2)
const SERVO_STATE_2_TORQUE_ENABLED = UInt32(1 << 3)
const SERVO_STATE_ALIGNED = UInt32(1 << 4)
const SERVO_STATE_PAIR_ONLINE = SERVO_STATE_1_ONLINE | SERVO_STATE_2_ONLINE
const SERVO_STATE_PAIR_TORQUE_ENABLED =
    SERVO_STATE_1_TORQUE_ENABLED | SERVO_STATE_2_TORQUE_ENABLED
const WIND_SENSOR_MIN_VOLTAGE = 0.0f0
const WIND_SENSOR_MAX_VOLTAGE = 5.0f0
const WIND_SENSOR_METRES_PER_SECOND_PER_VOLT = 3.0f0
const WIND_MAX_SLEW_RATE_MPS2 = 5.0f0
const WIND_SLEW_TOLERANCE_MPS = 0.05f0
const WIND_DROPOUT_CONFIRM_SECONDS = 0.30f0
const WIND_EWMA_TAU_SECONDS = 0.10f0
const INCHES_TO_METRES = 0.0254

mutable struct CaptureWriter
    partial_path::String
    final_path::String
    io::IOStream
    row_count::UInt64
    last_flush_ns::UInt64
end

struct CaptureError <: Exception
    message::String
end

Base.showerror(io::IO, error::CaptureError) = print(io, error.message)

struct PlotSample
    time_s::Float64
    pitch_degrees::Float32
    yaw_degrees::Float32
    adc0_voltage::Float32
    wind_valid::Bool
    wind_speed_mps::Float32
    rpm::Float32
    rpm_target::Float32
    ctrl_saturated::Float32
    esc_throttle::Float32
end

mutable struct WindSpeedEstimator
    accepted_speed_mps::Float32
    latest_speed_mps::Float32
    suspect_elapsed_s::Float32
    has_value::Bool
end

WindSpeedEstimator() = WindSpeedEstimator(0.0f0, 0.0f0, 0.0f0, false)

function _set_if_changed!(observable::Observable, value)
    observable[] == value || (observable[] = value)
    return value
end

function _axis_dimension_limits(axis, dimension::Integer)
    limits = axis.targetlimits[]
    lower = Float64(limits.origin[dimension])
    return lower, lower + Float64(limits.widths[dimension])
end

function _xlims_if_changed!(axis, lower::Real, upper::Real; atol::Real = 0.0)
    current_lower, current_upper = _axis_dimension_limits(axis, 1)
    if !isapprox(current_lower, lower; atol, rtol = 0) ||
            !isapprox(current_upper, upper; atol, rtol = 0)
        xlims!(axis, lower, upper)
        return true
    end
    return false
end

function _ylims_if_changed!(axis, lower::Real, upper::Real; atol::Real = 0.0)
    current_lower, current_upper = _axis_dimension_limits(axis, 2)
    if !isapprox(current_lower, lower; atol, rtol = 0) ||
            !isapprox(current_upper, upper; atol, rtol = 0)
        ylims!(axis, lower, upper)
        return true
    end
    return false
end

function _median!(values::Vector{Float32})
    sort!(values)
    middle = (length(values) + 1) >>> 1
    isodd(length(values)) && return values[middle]
    return (values[middle] + values[middle + 1]) / 2
end

function update_wind_speed!(estimator::WindSpeedEstimator, voltages, elapsed_s::Real)
    dt = Float32(elapsed_s)
    isfinite(dt) && dt > 0 || throw(ArgumentError("wind estimator elapsed time must be positive"))
    valid_voltages = Float32[]
    for voltage in voltages
        value = Float32(voltage)
        if isfinite(value) && WIND_SENSOR_MIN_VOLTAGE <= value <= WIND_SENSOR_MAX_VOLTAGE
            push!(valid_voltages, value)
        end
    end
    if isempty(valid_voltages)
        estimator.suspect_elapsed_s = 0.0f0
        return (; speed_mps = estimator.latest_speed_mps, valid = false)
    end

    packet_speed = WIND_SENSOR_METRES_PER_SECOND_PER_VOLT * _median!(valid_voltages)
    if !estimator.has_value
        estimator.accepted_speed_mps = packet_speed
        estimator.latest_speed_mps = packet_speed
        estimator.suspect_elapsed_s = 0.0f0
        estimator.has_value = true
        return (; speed_mps = estimator.latest_speed_mps, valid = true)
    end

    maximum_change = WIND_MAX_SLEW_RATE_MPS2 * dt
    change = packet_speed - estimator.accepted_speed_mps
    if abs(change) <= maximum_change + WIND_SLEW_TOLERANCE_MPS
        estimator.accepted_speed_mps = packet_speed
        estimator.suspect_elapsed_s = 0.0f0
    else
        estimator.suspect_elapsed_s += dt
        # Half a packet is the natural timing tolerance here and avoids a
        # floating-point accumulation delaying an exact 0.30 s confirmation.
        if estimator.suspect_elapsed_s + dt / 2 < WIND_DROPOUT_CONFIRM_SECONDS
            return (; speed_mps = estimator.latest_speed_mps, valid = false)
        end
        estimator.accepted_speed_mps += clamp(change, -maximum_change, maximum_change)
    end

    alpha = dt / (WIND_EWMA_TAU_SECONDS + dt)
    estimator.latest_speed_mps +=
        alpha * (estimator.accepted_speed_mps - estimator.latest_speed_mps)
    return (; speed_mps = estimator.latest_speed_mps, valid = true)
end

function reset!(estimator::WindSpeedEstimator)
    estimator.accepted_speed_mps = 0.0f0
    estimator.latest_speed_mps = 0.0f0
    estimator.suspect_elapsed_s = 0.0f0
    estimator.has_value = false
    return estimator
end

struct ServoCaptureSample
    servo1_angle_degrees::Float32
    servo2_angle_degrees::Float32
    target_degrees::Float32
    temperature_c::Float32
    voltage_v::Float32
    state::UInt32
end

const ZERO_SERVO_CAPTURE_SAMPLE =
    ServoCaptureSample(0.0f0, 0.0f0, 0.0f0, 0.0f0, 0.0f0, UInt32(0))

mutable struct PlotRingBuffer
    storage::Vector{PlotSample}
    first::Int
    count::Int
end

function PlotRingBuffer(capacity::Integer)
    capacity > 0 || throw(ArgumentError("plot buffer capacity must be positive"))
    return PlotRingBuffer(Vector{PlotSample}(undef, capacity), 1, 0)
end

Base.length(buffer::PlotRingBuffer) = buffer.count
Base.isempty(buffer::PlotRingBuffer) = iszero(buffer.count)
Base.firstindex(::PlotRingBuffer) = 1
Base.lastindex(buffer::PlotRingBuffer) = length(buffer)

function Base.getindex(buffer::PlotRingBuffer, index::Integer)
    @boundscheck checkbounds(1:buffer.count, index)
    physical = mod1(buffer.first + index - 1, length(buffer.storage))
    return @inbounds buffer.storage[physical]
end

function Base.push!(buffer::PlotRingBuffer, sample::PlotSample)
    capacity = length(buffer.storage)
    if buffer.count < capacity
        physical = mod1(buffer.first + buffer.count, capacity)
        buffer.count += 1
    else
        physical = buffer.first
        buffer.first = mod1(buffer.first + 1, capacity)
    end
    @inbounds buffer.storage[physical] = sample
    return buffer
end

function Base.empty!(buffer::PlotRingBuffer)
    buffer.first = 1
    buffer.count = 0
    return buffer
end

function _plot_buffer_capacity(sample_rate::Real, decimation::Integer, window_seconds::Real)
    sample_rate > 0 || throw(ArgumentError("sample rate must be positive"))
    decimation > 0 || throw(ArgumentError("decimation must be positive"))
    window_seconds > 0 || throw(ArgumentError("plot window must be positive"))
    samples = Float64(sample_rate) * Float64(window_seconds) / decimation
    isfinite(samples) && samples < typemax(Int) ||
        throw(ArgumentError("plot buffer capacity does not fit an Int"))
    return max(2, ceil(Int, samples) + 1)
end

function _resize_plot_buffer!(buffer::PlotRingBuffer, capacity::Integer)
    capacity > 0 || throw(ArgumentError("plot buffer capacity must be positive"))
    capacity == length(buffer.storage) && return buffer
    retained = min(buffer.count, capacity)
    first_retained = buffer.count - retained + 1
    storage = Vector{PlotSample}(undef, capacity)
    for index in 1:retained
        storage[index] = buffer[first_retained + index - 1]
    end
    buffer.storage = storage
    buffer.first = 1
    buffer.count = retained
    return buffer
end

function _plot_searchsortedfirst(buffer::PlotRingBuffer, time_s::Real)
    lower = 1
    upper = length(buffer) + 1
    while lower < upper
        middle = (lower + upper) >>> 1
        if middle <= length(buffer) && buffer[middle].time_s < time_s
            lower = middle + 1
        else
            upper = middle
        end
    end
    return lower
end

mutable struct WhirlApp
    host::String
    demo::Bool
    decimation::Int
    window_seconds::Float64
    sample_rate::Float64
    running::Bool
    busy::Bool
    session::UInt64
    device::Union{Nothing, HelicDAQ.Device}
    receiver::Union{Nothing, HelicDAQ.StreamReceiver}
    capture_directory::String
    capture::Union{Nothing, CaptureWriter}
    capture_lock::ReentrantLock
    total_samples::UInt64
    latest_ctrl_saturated::Float32
    wind_estimator::WindSpeedEstimator
    pitch_zero_degrees::Union{Nothing, Float32}
    yaw_zero_degrees::Union{Nothing, Float32}
    first_index::Union{Nothing, UInt64}
    previous_raw_index::Union{Nothing, UInt32}
    index_wraps::UInt64
    demo_index::UInt64
    dropped::UInt32
    lost_packets::Int
    plot_buffer::PlotRingBuffer
    plot_time::Observable{Vector{Float64}}
    plot_pitch_points::Observable{Vector{Point2f}}
    plot_yaw_points::Observable{Vector{Point2f}}
    plot_rpm_points::Observable{Vector{Point2f}}
    plot_target_points::Observable{Vector{Point2f}}
    plot_fft_pitch_points::Observable{Vector{Point2f}}
    plot_fft_yaw_points::Observable{Vector{Point2f}}
    plot_orbit_points::Observable{Vector{Point2f}}
    plot_orbit_current::Observable{Vector{Point2f}}
    status_text::Observable{String}
    stats_text::Observable{String}
    info_text::Observable{String}
    wind_text::Observable{String}
    rpm_text::Observable{String}
    pitch_text::Observable{String}
    yaw_text::Observable{String}
    offset_text::Observable{String}
    advance_ratio_text::Observable{String}
    motor_text::Observable{String}
    target_range_text::Observable{String}
    manual_step_text::Observable{String}
    servo_text::Observable{String}
    manual_throttle::Float32
    target_rpm::Float32
    propeller_diameter_inches::Union{Nothing, Float64}
    motor_mode::Symbol
    profile_set::MotorProfileSet
    motor_profile::MotorProfile
    armed::Bool
    tripped::Bool
    safety_flags::UInt32
    motor_busy::Bool
    last_motor_command_s::Float64
    servo_offset_degrees::Float32
    servo_position_degrees::Float32
    servo2_position_degrees::Float32
    servo_voltage_v::Float32
    servo_temperature_c::Float32
    servo_status::UInt32
    servo_state::UInt32
    servo_online::Bool
    servo_enabled::Bool
    servo_torque_enabled::Bool
    servo_aligned::Bool
    servo_busy::Bool
    last_servo_command_s::Float64
    lower_plot_mode::Symbol
    last_fft_update_s::Float64
    last_summary_update_s::Float64
    fft_max_frequency_hz::Float64
    angle_axis::Any
    rpm_axis::Any
    fft_axis::Any
    orbit_axis::Any
    lower_plot_button::Any
    fft_frequency_box::Any
    rpm_legend::Any
    fft_legend::Any
    save_path::Any
    target_rpm_box::Any
    propeller_diameter_box::Any
    servo_target_box::Any
    profile_menu::Any
    figure::Any
end

function WhirlApp(host, demo, decimation, window_seconds; capture_directory = CAPTURE_DIRECTORY)
    profile_set = load_motor_profiles()
    motor_profile = profile_by_id(profile_set, profile_set.default_id)
    retention_seconds = max(window_seconds, FFT_WINDOW_SECONDS)
    plot_capacity = _plot_buffer_capacity(DEFAULT_SAMPLE_RATE, decimation, retention_seconds)
    app = WhirlApp(
        host,
        demo,
        decimation,
        window_seconds,
        DEFAULT_SAMPLE_RATE,
        false,
        false,
        UInt64(0),
        nothing,
        nothing,
        abspath(capture_directory),
        nothing,
        ReentrantLock(),
        UInt64(0),
        0.0f0,
        WindSpeedEstimator(),
        nothing,
        nothing,
        nothing,
        nothing,
        UInt64(0),
        UInt64(0),
        UInt32(0),
        0,
        PlotRingBuffer(plot_capacity),
        Observable(Float64[]),
        Observable(Point2f[]),
        Observable(Point2f[]),
        Observable(Point2f[]),
        Observable(Point2f[]),
        Observable(Point2f[]),
        Observable(Point2f[]),
        Observable(Point2f[]),
        Observable(Point2f[]),
        Observable("Idle"),
        Observable("0 samples"),
        Observable(demo ? "Demo mode — click Start" : "Target: $host"),
        Observable("— m/s"),
        Observable("— RPM"),
        Observable("— °"),
        Observable("— °"),
        Observable("— °"),
        Observable("—"),
        Observable("DISARMED · MANUAL · 0%"),
        Observable("RPM target: 0 / $(Int(motor_profile.target_min_rpm))–$(Int(motor_profile.target_max_rpm))"),
        Observable("↑/↓: one ESC step · Space: STOP"),
        Observable("SERVO PAIR OFFLINE · align before J/K · Space = release torque"),
        0.0f0,
        0.0f0,
        nothing,
        :manual,
        profile_set,
        motor_profile,
        false,
        false,
        UInt32(0),
        false,
        -Inf,
        0.0f0,
        0.0f0,
        0.0f0,
        0.0f0,
        0.0f0,
        UInt32(0),
        UInt32(0),
        false,
        false,
        false,
        false,
        false,
        -Inf,
        :rpm,
        -Inf,
        -Inf,
        FFT_MAX_FREQUENCY_HZ,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
        nothing,
    )
    _update_profile_text!(app)
    return app
end

function build_figure!(app::WhirlApp)
    set_theme!(
        Theme(
            fontsize = 16,
            backgroundcolor = RGBf(0.965, 0.973, 0.985),
            Axis = (
                backgroundcolor = :white,
                xgridcolor = RGBf(0.87, 0.89, 0.93),
                ygridcolor = RGBf(0.87, 0.89, 0.93),
                topspinevisible = false,
                rightspinevisible = false,
            ),
        ),
    )
    # Keep the canvas close to a 16:10 desktop aspect ratio. A taller canvas
    # gets clipped when GLMakie scales the window to the available screen.
    figure = Figure(; size = (1540, 960), figure_padding = 18)
    rowgap!(figure.layout, 6)
    Label(
        figure[1, 1:2],
        "HELIC-DAQ · Whirl Rig Live Monitor";
        fontsize = 25,
        font = :bold,
        color = RGBf(0.08, 0.15, 0.28),
        tellwidth = false,
    )
    mode_label = app.demo ? "SIMULATED INPUT" : "ETHERNET · $(app.host)"
    Label(
        figure[2, 1:2],
        mode_label;
        fontsize = 12,
        color = RGBf(0.32, 0.42, 0.58),
        tellwidth = false,
    )

    angle_axis = Axis(
        figure[3, 1];
        title = "Encoder angle",
        xlabel = "Time [s]",
        ylabel = "Angle [deg]",
    )
    lower_plots = GridLayout(; colgap = 18)
    figure[4, 1] = lower_plots
    speed_panel = GridLayout(; rowgap = 4)
    lower_plots[1, 1] = speed_panel
    rpm_axis = Axis(
        speed_panel[1, 1];
        title = "Rotor speed",
        xlabel = "Time [s]",
        ylabel = "Speed [RPM]",
    )
    fft_axis = Axis(
        speed_panel[1, 1];
        title = "Angle FFT · trailing 10 s",
        xlabel = "Frequency [Hz]",
        ylabel = "Amplitude [deg]",
    )
    GLMakie.Makie.hide!(fft_axis)
    lower_plot_controls = GridLayout(; colgap = 8)
    speed_panel[2, 1] = lower_plot_controls
    lower_plot_button = Button(
        lower_plot_controls[1, 1];
        label = "Show angle FFT",
        height = 30,
        width = 150,
        tellwidth = false,
    )
    Label(
        lower_plot_controls[1, 2],
        "FFT max [Hz]";
        fontsize = 12,
        halign = :right,
        tellwidth = false,
    )
    fft_frequency_box = Textbox(
        lower_plot_controls[1, 3];
        placeholder = string(Int(FFT_MAX_FREQUENCY_HZ)),
        height = 30,
        width = 75,
        tellwidth = false,
        halign = :left,
    )
    rowsize!(speed_panel, 2, Fixed(30))
    orbit_axis = Axis(
        lower_plots[1, 2];
        title = "Pitch–yaw orbit (orange = latest)",
        xlabel = "Yaw [deg]",
        ylabel = "Pitch [deg]",
        aspect = DataAspect(),
    )
    lines!(angle_axis, app.plot_pitch_points; color = RGBf(0.1, 0.42, 0.9), linewidth = 2, label = "Pitch")
    lines!(angle_axis, app.plot_yaw_points; color = RGBf(0.92, 0.28, 0.32), linewidth = 2, label = "Yaw")
    lines!(rpm_axis, app.plot_rpm_points; color = RGBf(0.12, 0.66, 0.46), linewidth = 2.2, label = "Measured")
    lines!(
        rpm_axis,
        app.plot_target_points;
        color = RGBf(0.93, 0.45, 0.12),
        linewidth = 2,
        linestyle = :dash,
        label = "Target",
    )
    lines!(fft_axis, app.plot_fft_pitch_points; color = RGBf(0.1, 0.42, 0.9), linewidth = 2, label = "Pitch")
    lines!(fft_axis, app.plot_fft_yaw_points; color = RGBf(0.92, 0.28, 0.32), linewidth = 2, label = "Yaw")
    hlines!(orbit_axis, [0.0]; color = RGBf(0.68, 0.71, 0.76), linewidth = 1, linestyle = :dot)
    vlines!(orbit_axis, [0.0]; color = RGBf(0.68, 0.71, 0.76), linewidth = 1, linestyle = :dot)
    lines!(
        orbit_axis,
        app.plot_orbit_points;
        color = RGBf(0.43, 0.25, 0.78),
        linewidth = 2,
    )
    scatter!(
        orbit_axis,
        app.plot_orbit_current;
        color = RGBf(0.93, 0.45, 0.12),
        markersize = 11,
        strokecolor = :white,
        strokewidth = 1.5,
    )
    axislegend(angle_axis; position = :lb, framevisible = false, orientation = :horizontal)
    rpm_legend = axislegend(rpm_axis; position = :lb, framevisible = false, orientation = :horizontal)
    fft_legend = axislegend(fft_axis; position = :rt, framevisible = false, orientation = :horizontal)
    GLMakie.Makie.hide!(fft_legend)
    ylims!(angle_axis, -ANGLE_MARGIN_DEGREES, ANGLE_MARGIN_DEGREES)
    ylims!(rpm_axis, 0, 6_500)
    xlims!(angle_axis, 0, app.window_seconds)
    xlims!(rpm_axis, 0, app.window_seconds)
    xlims!(fft_axis, 0, FFT_MAX_FREQUENCY_HZ)
    ylims!(fft_axis, 0, FFT_MINIMUM_AMPLITUDE_DEGREES)
    xlims!(orbit_axis, -ORBIT_MINIMUM_EXTENT_DEGREES, ORBIT_MINIMUM_EXTENT_DEGREES)
    ylims!(orbit_axis, -ORBIT_MINIMUM_EXTENT_DEGREES, ORBIT_MINIMUM_EXTENT_DEGREES)
    colsize!(lower_plots, 1, Relative(0.5))
    colsize!(lower_plots, 2, Relative(0.5))

    controls = GridLayout(;
        tellwidth = true,
        width = 380,
        valign = :top,
        rowgap = 2,
    )
    figure[3:4, 2] = controls
    live_summary = GridLayout(; colgap = 10, rowgap = 2)
    controls[1, 1] = live_summary
    metric_specs = (
        ("WIND SPEED", app.wind_text, RGBf(0.05, 0.48, 0.72)),
        ("ROTOR SPEED", app.rpm_text, RGBf(0.08, 0.52, 0.36)),
        ("PITCH", app.pitch_text, RGBf(0.1, 0.42, 0.9)),
        ("YAW", app.yaw_text, RGBf(0.92, 0.28, 0.32)),
        ("TOTAL OFFSET", app.offset_text, RGBf(0.43, 0.25, 0.78)),
        ("ADVANCE RATIO J", app.advance_ratio_text, RGBf(0.93, 0.45, 0.12)),
    )
    for (index, (title, value, color)) in enumerate(metric_specs)
        row = 1 + (index - 1) ÷ 4
        column = 1 + (index - 1) % 4
        metric = GridLayout(; rowgap = 0)
        live_summary[row, column] = metric
        Label(
            metric[1, 1],
            title;
            fontsize = 9,
            font = :bold,
            halign = :left,
            tellwidth = false,
            color = RGBf(0.32, 0.42, 0.58),
        )
        Label(
            metric[2, 1],
            value;
            fontsize = 16,
            font = :bold,
            halign = :left,
            tellwidth = false,
            color,
        )
        rowsize!(metric, 1, Fixed(10))
        rowsize!(metric, 2, Fixed(19))
    end
    diameter_metric = GridLayout(; rowgap = 0)
    live_summary[2, 3:4] = diameter_metric
    Label(
        diameter_metric[1, 1],
        "PROP DIAMETER [in]";
        fontsize = 9,
        font = :bold,
        halign = :left,
        tellwidth = false,
        color = RGBf(0.32, 0.42, 0.58),
    )
    propeller_diameter_box = Textbox(
        diameter_metric[2, 1];
        placeholder = "e.g. 8",
        height = 21,
        width = 172,
        tellwidth = false,
        halign = :left,
    )
    rowsize!(diameter_metric, 1, Fixed(10))
    rowsize!(diameter_metric, 2, Fixed(19))

    motor_controls = GridLayout(; colgap = 8, rowgap = 2)
    controls[2, 1] = motor_controls
    profile_options = [(profile.label, profile.id) for profile in app.profile_set.profiles]
    profile_menu = Menu(
        motor_controls[1, 1:2];
        options = profile_options,
        default = app.motor_profile.label,
        height = 30,
        width = 360,
        tellwidth = false,
    )
    manual_button = Button(motor_controls[2, 1]; label = "Manual", height = 30, width = 172, tellwidth = false)
    speed_button = Button(motor_controls[2, 2]; label = "Closed loop", height = 30, width = 172, tellwidth = false)
    Label(
        motor_controls[3, 1],
        app.target_range_text;
        halign = :left,
        tellwidth = false,
        width = 172,
        fontsize = 11,
    )
    target_rpm_box = Textbox(
        motor_controls[3, 2];
        placeholder = "e.g. 2500",
        height = 30,
        width = 172,
        tellwidth = false,
        halign = :left,
    )
    arm_button = Button(
        motor_controls[4, 1];
        label = "ARM",
        height = 30,
        width = 172,
        tellwidth = false,
        buttoncolor = RGBf(0.15, 0.67, 0.46),
        buttoncolor_hover = RGBf(0.11, 0.58, 0.39),
        labelcolor = :white,
        labelcolor_hover = :white,
    )
    stop_button = Button(
        motor_controls[4, 2];
        label = "STOP / DISARM",
        height = 30,
        width = 172,
        tellwidth = false,
        buttoncolor = RGBf(0.76, 0.16, 0.2),
        buttoncolor_hover = RGBf(0.62, 0.1, 0.14),
        labelcolor = :white,
        labelcolor_hover = :white,
    )
    Label(
        motor_controls[5, 1:2],
        app.manual_step_text;
        halign = :left,
        tellwidth = false,
        width = 360,
        fontsize = 11,
        color = RGBf(0.32, 0.38, 0.48),
        word_wrap = true,
    )
    Label(
        motor_controls[6, 1:2],
        app.motor_text;
        halign = :left,
        tellwidth = false,
        width = 360,
        fontsize = 12,
        font = :bold,
        color = RGBf(0.55, 0.12, 0.16),
        word_wrap = true,
    )
    Label(
        motor_controls[7, 1:2],
        "Servo control · J/K = 0.5° trim · hard limit ±100°";
        halign = :left,
        tellwidth = false,
        width = 360,
        fontsize = 11,
        color = RGBf(0.32, 0.38, 0.48),
        word_wrap = true,
    )
    align_servo_button = Button(
        motor_controls[8, 1:2];
        label = "ALIGN SERVOS (rod detached)",
        height = 30,
        width = 360,
        tellwidth = false,
        buttoncolor = RGBf(0.24, 0.48, 0.78),
        buttoncolor_hover = RGBf(0.18, 0.39, 0.69),
        labelcolor = :white,
        labelcolor_hover = :white,
    )
    Label(
        motor_controls[9, 1],
        "Fast target [°]";
        halign = :left,
        tellwidth = false,
        width = 172,
        fontsize = 11,
        color = RGBf(0.68, 0.16, 0.12),
    )
    servo_target_box = Textbox(
        motor_controls[9, 2];
        placeholder = "Enter = max speed",
        height = 30,
        width = 172,
        tellwidth = false,
        halign = :left,
    )
    Label(
        motor_controls[10, 1:2],
        app.servo_text;
        halign = :left,
        tellwidth = false,
        width = 360,
        fontsize = 12,
        font = :bold,
        color = RGBf(0.14, 0.32, 0.58),
        word_wrap = true,
    )

    acquisition_controls = GridLayout(; colgap = 8, rowgap = 2)
    controls[3, 1] = acquisition_controls
    Label(acquisition_controls[1, 1:2], "Acquisition"; fontsize = 16, font = :bold, halign = :left, tellwidth = false)
    start_button = Button(
        acquisition_controls[2, 1];
        label = "Start",
        height = 30,
        width = 172,
        tellwidth = false,
        buttoncolor = RGBf(0.15, 0.67, 0.46),
        buttoncolor_hover = RGBf(0.11, 0.58, 0.39),
        labelcolor = :white,
        labelcolor_hover = :white,
    )
    pause_button = Button(
        acquisition_controls[2, 2];
        label = "Pause + Disarm",
        height = 30,
        width = 172,
        tellwidth = false,
        buttoncolor = RGBf(0.96, 0.65, 0.16),
        buttoncolor_hover = RGBf(0.88, 0.55, 0.1),
        labelcolor = :white,
        labelcolor_hover = :white,
    )
    save_button = Button(
        acquisition_controls[3, 1];
        label = "Save CSV",
        height = 30,
        width = 172,
        tellwidth = false,
        buttoncolor = RGBf(0.16, 0.43, 0.78),
        buttoncolor_hover = RGBf(0.12, 0.35, 0.69),
        labelcolor = :white,
        labelcolor_hover = :white,
    )
    clear_button = Button(
        acquisition_controls[3, 2];
        label = "Clear",
        height = 30,
        width = 172,
        tellwidth = false,
        buttoncolor = RGBf(0.76, 0.29, 0.34),
        buttoncolor_hover = RGBf(0.67, 0.22, 0.28),
        labelcolor = :white,
        labelcolor_hover = :white,
    )
    recover_button = Button(
        acquisition_controls[4, 1:2];
        label = "Recover crash files",
        height = 26,
        width = 360,
        tellwidth = false,
    )
    save_path = Textbox(
        acquisition_controls[5, 1:2];
        placeholder = "Save path (optional) · Enter",
        height = 28,
        tellwidth = false,
        halign = :left,
    )

    status_controls = GridLayout(; rowgap = 2)
    controls[4, 1] = status_controls
    Label(status_controls[1, 1], app.status_text; fontsize = 15, font = :bold, halign = :left, tellwidth = false)
    Label(
        status_controls[2, 1],
        app.stats_text;
        fontsize = 10,
        halign = :left,
        tellwidth = false,
        width = 360,
        word_wrap = true,
        color = RGBf(0.25, 0.32, 0.43),
    )
    Label(
        status_controls[3, 1],
        app.info_text;
        halign = :left,
        tellwidth = false,
        width = 360,
        fontsize = 11,
        color = RGBf(0.25, 0.32, 0.43),
        justification = :left,
        word_wrap = true,
    )
    colsize!(figure.layout, 1, Relative(0.74))
    colsize!(figure.layout, 2, Fixed(400))
    rowsize!(figure.layout, 3, Relative(0.5))
    rowsize!(figure.layout, 4, Relative(0.5))

    app.angle_axis = angle_axis
    app.rpm_axis = rpm_axis
    app.fft_axis = fft_axis
    app.orbit_axis = orbit_axis
    app.lower_plot_button = lower_plot_button
    app.fft_frequency_box = fft_frequency_box
    app.rpm_legend = rpm_legend
    app.fft_legend = fft_legend
    app.save_path = save_path
    app.target_rpm_box = target_rpm_box
    app.propeller_diameter_box = propeller_diameter_box
    app.servo_target_box = servo_target_box
    app.profile_menu = profile_menu
    app.figure = figure

    on(start_button.clicks) do _
        @async start_receiving!(app)
        return nothing
    end
    on(pause_button.clicks) do _
        @async pause_receiving!(app)
        return nothing
    end
    on(save_button.clicks) do _
        @async save_csv!(app)
        return nothing
    end
    on(clear_button.clicks) do _
        clear_data!(app)
        return nothing
    end
    on(lower_plot_button.clicks) do _
        mode = app.lower_plot_mode == :rpm ? :fft : :rpm
        set_lower_plot_mode!(app, mode)
        return nothing
    end
    on(recover_button.clicks) do _
        @async recover_partial_captures!(app)
        return nothing
    end
    on(profile_menu.selection) do profile_id
        isnothing(profile_id) || @async select_motor_profile!(app, String(profile_id))
        return nothing
    end
    on(manual_button.clicks) do _
        @async select_motor_mode!(app, :manual)
        return nothing
    end
    on(speed_button.clicks) do _
        @async select_motor_mode!(app, :speed)
        return nothing
    end
    on(arm_button.clicks) do _
        @async arm_motor!(app)
        return nothing
    end
    on(stop_button.clicks) do _
        @async emergency_stop!(app)
        return nothing
    end
    on(align_servo_button.clicks) do _
        @async align_servos!(app)
        return nothing
    end
    on(servo_target_box.stored_string) do text
        isnothing(text) || @async command_fast_servo_target!(app, text)
        return nothing
    end
    on(target_rpm_box.stored_string) do text
        isnothing(text) || @async set_target_rpm!(app, text)
        return nothing
    end
    on(propeller_diameter_box.stored_string) do text
        isnothing(text) || set_propeller_diameter!(app, text)
        return nothing
    end
    on(fft_frequency_box.stored_string) do text
        isnothing(text) || set_fft_max_frequency!(app, text)
        return nothing
    end
    on(events(figure).keyboardbutton, priority = 10) do event
        typing = target_rpm_box.focused[] || propeller_diameter_box.focused[] ||
            fft_frequency_box.focused[] || save_path.focused[] || servo_target_box.focused[]
        active = event.action == Keyboard.press || event.action == Keyboard.repeat
        if !typing && active && event.key in (Keyboard.up, Keyboard.down)
            direction = event.key == Keyboard.up ? 1 : -1
            @async adjust_manual_throttle!(app, direction)
            return Consume(true)
        elseif !typing && active && event.key in (Keyboard.j, Keyboard.k)
            direction = event.key == Keyboard.k ? 1 : -1
            @async adjust_servo!(app, direction)
            return Consume(true)
        elseif !typing && event.action == Keyboard.press && event.key == Keyboard.space
            @async emergency_stop!(app)
            return Consume(true)
        end
        return Consume(false)
    end
    on(events(figure).window_open) do is_open
        !is_open && @async shutdown!(app)
        return nothing
    end
    return figure
end

function _record_index!(app::WhirlApp, raw::UInt32)
    previous = app.previous_raw_index
    if !isnothing(previous) && raw < previous && previous - raw > (UInt32(1) << 31)
        app.index_wraps += 1
    end
    app.previous_raw_index = raw
    extended = (app.index_wraps << 32) + UInt64(raw)
    isnothing(app.first_index) && (app.first_index = extended)
    return extended
end

function _zero_relative_angle(angle::Float32, zero::Float32)
    return mod(angle - zero + 180.0f0, 360.0f0) - 180.0f0
end

function _angle_plot_limits(pitch, yaw)
    absolute_maximum = max(maximum(abs, pitch), maximum(abs, yaw))
    extent = absolute_maximum + ANGLE_MARGIN_DEGREES
    return -Float64(extent), Float64(extent)
end

function _orbit_plot_limits(pitch, yaw)
    absolute_maximum = max(maximum(abs, pitch), maximum(abs, yaw))
    extent = max(
        ORBIT_MINIMUM_EXTENT_DEGREES,
        (1 + ORBIT_MARGIN_FRACTION) * absolute_maximum,
    )
    return -Float64(extent), Float64(extent)
end

function _rpm_plot_limits(rpm)
    value = Float64(rpm)
    return max(0.0, value - RPM_MARGIN), value + RPM_MARGIN
end

function _interpolated_angle_window(
        buffer::PlotRingBuffer,
        sample_rate::Real,
        decimation::Integer;
        window_seconds::Real = FFT_WINDOW_SECONDS,
    )
    sample_rate > 0 || throw(ArgumentError("sample rate must be positive"))
    decimation > 0 || throw(ArgumentError("decimation must be positive"))
    window_seconds > 0 || throw(ArgumentError("FFT window must be positive"))
    length(buffer) >= 2 || return (pitch = Float64[], yaw = Float64[], sample_rate = 0.0)

    effective_rate = Float64(sample_rate) / decimation
    latest_time = buffer[end].time_s
    earliest_index = _plot_searchsortedfirst(buffer, latest_time - window_seconds)
    available_duration = latest_time - buffer[earliest_index].time_s
    sample_count = min(
        round(Int, window_seconds * effective_rate),
        floor(Int, available_duration * effective_rate) + 1,
    )
    sample_count >= 4 || return (pitch = Float64[], yaw = Float64[], sample_rate = effective_rate)

    first_time = latest_time - (sample_count - 1) / effective_rate
    source_index = max(1, _plot_searchsortedfirst(buffer, first_time) - 1)
    pitch = Vector{Float64}(undef, sample_count)
    yaw = Vector{Float64}(undef, sample_count)
    for output_index in 1:sample_count
        sample_time = first_time + (output_index - 1) / effective_rate
        while source_index < length(buffer) && buffer[source_index + 1].time_s < sample_time
            source_index += 1
        end
        lower = buffer[source_index]
        if source_index == length(buffer)
            pitch[output_index] = lower.pitch_degrees
            yaw[output_index] = lower.yaw_degrees
            continue
        end
        upper = buffer[source_index + 1]
        interval = upper.time_s - lower.time_s
        fraction = iszero(interval) ? 0.0 : clamp((sample_time - lower.time_s) / interval, 0.0, 1.0)
        pitch[output_index] = lower.pitch_degrees + fraction * (upper.pitch_degrees - lower.pitch_degrees)
        yaw[output_index] = lower.yaw_degrees + fraction * (upper.yaw_degrees - lower.yaw_degrees)
    end
    return (; pitch, yaw, sample_rate = effective_rate)
end

function _amplitude_spectrum(
        values::AbstractVector,
        sample_rate::Real;
        max_frequency::Real = FFT_MAX_FREQUENCY_HZ,
    )
    sample_rate > 0 || throw(ArgumentError("sample rate must be positive"))
    max_frequency > 0 || throw(ArgumentError("maximum frequency must be positive"))
    sample_count = length(values)
    sample_count >= 4 || return (frequency_hz = Float64[], amplitude = Float64[])

    average = sum(values) / sample_count
    windowed = Vector{Float64}(undef, sample_count)
    window_sum = 0.0
    for index in eachindex(values)
        window = 0.5 - 0.5 * cospi(2 * (index - 1) / (sample_count - 1))
        windowed[index] = (Float64(values[index]) - average) * window
        window_sum += window
    end
    transform = rfft(windowed)
    amplitude = 2 .* abs.(transform) ./ window_sum
    iseven(sample_count) && (amplitude[end] /= 2)
    frequency_hz = collect((0:(length(transform) - 1)) .* (Float64(sample_rate) / sample_count))
    last_bin = searchsortedlast(frequency_hz, min(Float64(max_frequency), Float64(sample_rate) / 2))
    last_bin >= 2 || return (frequency_hz = Float64[], amplitude = Float64[])
    return (
        frequency_hz = frequency_hz[2:last_bin],
        amplitude = amplitude[2:last_bin],
    )
end

function _parse_fft_max_frequency(text::AbstractString, sample_rate::Real, decimation::Integer)
    value = tryparse(Float64, strip(text))
    isnothing(value) && throw(ArgumentError("FFT maximum frequency must be a number"))
    isfinite(value) || throw(ArgumentError("FFT maximum frequency must be finite"))
    minimum_frequency = 1 / FFT_WINDOW_SECONDS
    value >= minimum_frequency || throw(
        ArgumentError(
            "FFT maximum frequency must be at least $minimum_frequency Hz",
        ),
    )
    sample_rate > 0 || throw(ArgumentError("sample rate must be positive"))
    decimation > 0 || throw(ArgumentError("decimation must be positive"))
    nyquist = Float64(sample_rate) / (2 * decimation)
    return (requested = value, applied = min(value, nyquist), nyquist)
end

function set_fft_max_frequency!(app::WhirlApp, text::AbstractString)
    limit = try
        _parse_fft_max_frequency(text, app.sample_rate, app.decimation)
    catch error
        app.status_text[] = "Invalid FFT range"
        app.info_text[] = sprint(showerror, error)
        return nothing
    end
    app.fft_max_frequency_hz = limit.applied
    app.last_fft_update_s = -Inf
    xlims!(app.fft_axis, 0, limit.applied)
    app.lower_plot_mode == :fft && update_fft!(app; force = true)
    _restore_normal_status!(app)
    app.info_text[] = if limit.requested > limit.applied
        @sprintf(
            "FFT range limited to 0–%.1f Hz by the %.1f Hz Nyquist frequency",
            limit.applied,
            limit.nyquist,
        )
    else
        @sprintf("FFT display range set to 0–%.1f Hz", limit.applied)
    end
    return nothing
end

function update_fft!(app::WhirlApp; force::Bool = false)
    app.lower_plot_mode == :fft || return nothing
    current_time = time()
    !force && current_time - app.last_fft_update_s < FFT_REFRESH_SECONDS && return nothing
    app.last_fft_update_s = current_time
    inputs = _interpolated_angle_window(
        app.plot_buffer,
        app.sample_rate,
        app.decimation,
    )
    if length(inputs.pitch) < 4
        app.plot_fft_pitch_points[] = Point2f[]
        app.plot_fft_yaw_points[] = Point2f[]
        ylims!(app.fft_axis, 0, FFT_MINIMUM_AMPLITUDE_DEGREES)
        xlims!(
            app.fft_axis,
            0,
            min(app.fft_max_frequency_hz, app.sample_rate / (2 * app.decimation)),
        )
        return nothing
    end
    pitch_spectrum = _amplitude_spectrum(
        inputs.pitch,
        inputs.sample_rate;
        max_frequency = app.fft_max_frequency_hz,
    )
    yaw_spectrum = _amplitude_spectrum(
        inputs.yaw,
        inputs.sample_rate;
        max_frequency = app.fft_max_frequency_hz,
    )
    app.plot_fft_pitch_points[] = Point2f.(
        pitch_spectrum.frequency_hz,
        pitch_spectrum.amplitude,
    )
    app.plot_fft_yaw_points[] = Point2f.(
        yaw_spectrum.frequency_hz,
        yaw_spectrum.amplitude,
    )
    maximum_amplitude = max(
        maximum(pitch_spectrum.amplitude; init = 0.0),
        maximum(yaw_spectrum.amplitude; init = 0.0),
    )
    upper = max(FFT_MINIMUM_AMPLITUDE_DEGREES, 1.1 * maximum_amplitude)
    ylims!(app.fft_axis, 0, upper)
    xlims!(app.fft_axis, 0, min(app.fft_max_frequency_hz, inputs.sample_rate / 2))
    return nothing
end

function set_lower_plot_mode!(app::WhirlApp, mode::Symbol)
    mode in (:rpm, :fft) || throw(ArgumentError("lower plot mode must be :rpm or :fft"))
    app.lower_plot_mode = mode
    if mode == :fft
        GLMakie.Makie.hide!(app.rpm_axis)
        GLMakie.Makie.hide!(app.rpm_legend)
        GLMakie.Makie.unhide!(app.fft_axis)
        GLMakie.Makie.unhide!(app.fft_legend)
        app.lower_plot_button.label[] = "Show rotor speed"
        app.last_fft_update_s = -Inf
        update_fft!(app; force = true)
    else
        GLMakie.Makie.hide!(app.fft_axis)
        GLMakie.Makie.hide!(app.fft_legend)
        GLMakie.Makie.unhide!(app.rpm_axis)
        GLMakie.Makie.unhide!(app.rpm_legend)
        app.lower_plot_button.label[] = "Show angle FFT"
    end
    return nothing
end

function _motor_device_available(app::WhirlApp)
    return !isnothing(app.device) && isopen(app.device)
end

function _normal_status(app::WhirlApp)
    if app.running
        return app.demo ? "Receiving · DEMO" : "Receiving · LIVE"
    end
    return app.status_text[] == "Paused" ? "Paused" : "Idle"
end

function _restore_normal_status!(app::WhirlApp)
    app.tripped || (app.status_text[] = _normal_status(app))
    return nothing
end

function _update_motor_text!(app::WhirlApp)
    safety = app.tripped ? "TRIPPED" : (app.armed ? "ARMED" : "DISARMED")
    mode = app.motor_mode == :manual ? "MANUAL" : "CLOSED LOOP"
    command = if app.motor_mode == :manual
        _format_throttle(app.manual_throttle, app.motor_profile)
    else
        @sprintf("%.0f RPM", app.target_rpm)
    end
    saturated = app.latest_ctrl_saturated != 0.0f0
    suffix = saturated && !app.tripped ? " · SATURATED / TARGET MAY BE UNREACHABLE" : ""
    _set_if_changed!(app.motor_text, "$safety · $mode · $command$suffix")
    return nothing
end

function _update_servo_text!(app::WhirlApp)
    if !app.servo_online
        first_state = app.servo_state & SERVO_STATE_1_ONLINE != 0 ? "online" : "offline"
        second_state = app.servo_state & SERVO_STATE_2_ONLINE != 0 ? "online" : "offline"
        _set_if_changed!(
            app.servo_text,
            "PAIR NOT READY · ID 1 $first_state · ID 2 $second_state · check unique IDs and 6 V",
        )
        return nothing
    end
    torque = app.servo_torque_enabled ? "ENABLED" : "TORQUE OFF"
    alignment = app.servo_aligned ? "ALIGNED" : "ALIGN REQUIRED"
    _set_if_changed!(
        app.servo_text,
        @sprintf(
            "%s · %s · S1 %+.1f° · S2 %+.1f° · target %+.1f° · %.1f V · %.0f °C · status 0x%04X",
            torque,
            alignment,
            app.servo_position_degrees,
            app.servo2_position_degrees,
            app.servo_offset_degrees,
            app.servo_voltage_v,
            app.servo_temperature_c,
            app.servo_status,
        ),
    )
    return nothing
end

"""Parse one finite angle within the supplied hard limits."""
function parse_servo_target(text, lower::Real, upper::Real)
    lower < upper || throw(ArgumentError("servo limits must be ordered"))
    value = tryparse(Float64, strip(String(text)))
    isnothing(value) && throw(ArgumentError("enter a numeric servo target in degrees"))
    isfinite(value) || throw(ArgumentError("servo target must be finite"))
    lower <= value <= upper || throw(
        ArgumentError(
            @sprintf("servo target must be between %.1f° and %.1f°", lower, upper),
        ),
    )
    return Float32(value)
end

"""Move a bounded servo offset by one signed keyboard step."""
function servo_step(
        current::Real,
        direction::Integer;
        step::Real = SERVO_STEP_DEGREES,
        lower::Real = SERVO_MIN_OFFSET_DEGREES,
        upper::Real = SERVO_MAX_OFFSET_DEGREES,
    )
    direction in (-1, 1) || throw(ArgumentError("direction must be -1 or 1"))
    step > 0 || throw(ArgumentError("servo step must be positive"))
    lower < upper || throw(ArgumentError("servo offset limits must be ordered"))
    return Float32(clamp(current + direction * step, lower, upper))
end

function initialise_servo_control!(app::WhirlApp)
    app.servo_offset_degrees = 0.0f0
    app.servo_position_degrees = 0.0f0
    app.servo2_position_degrees = 0.0f0
    app.servo_voltage_v = 0.0f0
    app.servo_temperature_c = 0.0f0
    app.servo_status = UInt32(0)
    app.servo_state = app.demo ? SERVO_STATE_PAIR_ONLINE : UInt32(0)
    app.servo_enabled = false
    app.servo_torque_enabled = false
    app.servo_aligned = false
    app.servo_online = app.demo
    if !app.demo
        _motor_device_available(app) || throw(HelicDAQ.DeviceError("servo control link is not connected"))
        # Remove torque before resetting the startup-relative target.
        app.device[:servo_enable] = UInt32(0)
        app.device[:servo_limits_deg] = Float32[
            SERVO_MIN_OFFSET_DEGREES,
            SERVO_MAX_OFFSET_DEGREES,
        ]
        app.device[:servo_offset_deg] = 0.0f0
        _sync_servo_state!(app; heartbeat = false)
    end
    _update_servo_text!(app)
    return nothing
end

function _sync_servo_state!(app::WhirlApp; heartbeat::Bool = true)
    if app.demo
        app.servo_online = true
        app.servo_torque_enabled = app.servo_enabled
        if app.servo_enabled
            app.servo_position_degrees = app.servo_offset_degrees
            app.servo2_position_degrees = app.servo_offset_degrees
        end
        app.servo_state = SERVO_STATE_PAIR_ONLINE |
            (app.servo_torque_enabled ? SERVO_STATE_PAIR_TORQUE_ENABLED : UInt32(0)) |
            (app.servo_aligned ? SERVO_STATE_ALIGNED : UInt32(0))
        _update_servo_text!(app)
        return nothing
    end
    _motor_device_available(app) || throw(HelicDAQ.DeviceError("servo control link is not connected"))
    app.servo_busy && return nothing
    app.servo_busy = true
    try
        heartbeat && app.servo_enabled && (app.device[:servo_enable] = UInt32(1))
        state = HelicDAQ.getparams(
            app.device,
            (
                :servo_state,
                :servo_position_deg,
                :servo2_position_deg,
                :servo_voltage_v,
                :servo_temperature_c,
                :servo_status,
            ),
        )
        flags = UInt32(state.servo_state)
        app.servo_state = flags
        app.servo_online = flags & SERVO_STATE_PAIR_ONLINE == SERVO_STATE_PAIR_ONLINE
        app.servo_torque_enabled =
            flags & SERVO_STATE_PAIR_TORQUE_ENABLED == SERVO_STATE_PAIR_TORQUE_ENABLED
        app.servo_aligned = flags & SERVO_STATE_ALIGNED != 0
        app.servo_position_degrees = Float32(state.servo_position_deg)
        app.servo2_position_degrees = Float32(state.servo2_position_deg)
        app.servo_voltage_v = Float32(state.servo_voltage_v)
        app.servo_temperature_c = Float32(state.servo_temperature_c)
        app.servo_status = UInt32(state.servo_status)
        if !app.servo_online
            app.servo_enabled = false
            app.servo_torque_enabled = false
            app.servo_aligned = false
        end
        _update_servo_text!(app)
    finally
        app.servo_busy = false
    end
    return nothing
end

function _format_throttle(throttle::Real, profile::MotorProfile)
    digits = profile.manual_step_throttle < 0.005 ? 2 : 0
    return @sprintf("%.*f%%", digits, 100 * throttle)
end

function _update_profile_text!(app::WhirlApp)
    profile = app.motor_profile
    _set_if_changed!(
        app.target_range_text,
        "RPM target: 0 / $(Int(profile.target_min_rpm))–$(Int(profile.target_max_rpm))",
    )
    pulse_step_us =
        profile.manual_step_throttle * (profile.esc_max_pulse_us - profile.esc_min_pulse_us)
    _set_if_changed!(
        app.manual_step_text,
        "↑/↓: ±$(_format_throttle(profile.manual_step_throttle, profile)) (≈$(@sprintf("%.1f", pulse_step_us)) µs) · Space: STOP",
    )
    return nothing
end

function _target_coefficients(device::HelicDAQ.Device, target_rpm::Real)
    count = HelicDAQ.parameter(device, :target_coeffs).count
    return target_coefficients(target_rpm; count)
end

function _write_motor_profile!(device::HelicDAQ.Device, profile::MotorProfile)
    device[:ctrl_kp] = profile.kp
    device[:ctrl_ki] = profile.ki
    device[:ctrl_ramp] = profile.ramp_per_s
    return nothing
end

function _apply_safety_snapshot!(app::WhirlApp, arm_value, safety_flags; report_trip::Bool = true)
    previous_tripped = app.tripped
    state = decode_safety_flags(safety_flags)
    app.safety_flags = UInt32(safety_flags)
    app.armed = arm_value != 0 && state.armed
    app.tripped = state.tripped
    if app.tripped
        app.status_text[] = "Motor safety trip"
        if report_trip && !previous_tripped
            app.info_text[] =
                "MCU latched an output trip; drive is at minimum. Check RPM feedback and overspeed diagnostics before re-arming."
        end
    elseif previous_tripped
        _restore_normal_status!(app)
        report_trip && (app.info_text[] = "MCU safety trip cleared by a new arm command")
    end
    _update_motor_text!(app)
    return state
end

function _sync_safety_state!(app::WhirlApp; report_trip::Bool = true)
    if app.demo
        flags = UInt32(app.armed) | (UInt32(app.tripped) << 1)
        return _apply_safety_snapshot!(app, UInt32(app.armed), flags; report_trip)
    end
    _motor_device_available(app) || throw(HelicDAQ.DeviceError("motor control link is not connected"))
    state = HelicDAQ.getparams(app.device, (:arm, :safety))
    return _apply_safety_snapshot!(app, state.arm, state.safety; report_trip)
end

function initialise_motor_control!(app::WhirlApp)
    app.manual_throttle = 0.0f0
    app.target_rpm = 0.0f0
    app.motor_mode = :manual
    app.armed = false
    app.tripped = false
    app.safety_flags = UInt32(0)
    if !app.demo
        # Disarm first: every later write may fail without leaving drive enabled.
        app.device[:arm] = UInt32(0)
        app.device[:ctrl_manual] = 0.0f0
        app.device[:ctrl_mode] = MANUAL_MODE
        app.device[:target_coeffs] = _target_coefficients(app.device, 0.0f0)
        _write_motor_profile!(app.device, app.motor_profile)
        _sync_safety_state!(app; report_trip = false)
    end
    _update_profile_text!(app)
    _update_motor_text!(app)
    return nothing
end

function select_motor_profile!(app::WhirlApp, profile_id::AbstractString)
    profile = profile_by_id(app.profile_set, profile_id)
    profile.id == app.motor_profile.id && return nothing
    previous_profile = app.motor_profile
    app.motor_busy && return nothing
    app.motor_busy = true
    try
        if !app.demo && _motor_device_available(app)
            # Profile changes are transactional from a safety perspective: the
            # first write removes drive before any gains or ranges are changed.
            app.device[:arm] = UInt32(0)
            app.device[:ctrl_manual] = 0.0f0
            app.device[:ctrl_mode] = MANUAL_MODE
            app.device[:target_coeffs] = _target_coefficients(app.device, 0.0f0)
            _write_motor_profile!(app.device, profile)
        elseif !app.demo && app.running
            throw(HelicDAQ.DeviceError("motor control link is not connected"))
        end
        app.motor_profile = profile
        app.manual_throttle = 0.0f0
        app.target_rpm = 0.0f0
        app.motor_mode = :manual
        app.armed = false
        app.tripped = false
        app.safety_flags = UInt32(0)
        !app.demo && _motor_device_available(app) &&
            _sync_safety_state!(app; report_trip = false)
        _update_profile_text!(app)
        _restore_normal_status!(app)
        app.info_text[] =
            "Profile $(profile.label) applied; manual limit $(_format_throttle(profile.manual_max_throttle, profile)), step $(_format_throttle(profile.manual_step_throttle, profile)), RPM range $(Int(profile.target_min_rpm))–$(Int(profile.target_max_rpm))"
    catch error
        if !isnothing(app.profile_menu)
            previous_index = findfirst(
                candidate -> candidate.id == previous_profile.id,
                app.profile_set.profiles,
            )
            isnothing(previous_index) || (app.profile_menu.i_selected[] = previous_index)
        end
        app.status_text[] = "Motor profile error"
        app.info_text[] = sprint(showerror, error)
    finally
        app.motor_busy = false
        _update_motor_text!(app)
    end
    return nothing
end

function select_motor_mode!(app::WhirlApp, mode::Symbol)
    mode in (:manual, :speed) || throw(ArgumentError("unknown motor mode '$mode'"))
    app.motor_busy && return nothing
    app.motor_busy = true
    try
        if !app.demo
            _motor_device_available(app) || throw(HelicDAQ.DeviceError("connect before selecting a motor mode"))
            app.device[:arm] = UInt32(0)
            app.device[:ctrl_mode] = mode == :manual ? MANUAL_MODE : SPEED_MODE
            _sync_safety_state!(app; report_trip = false)
        end
        app.demo && (app.armed = false)
        app.motor_mode = mode
        _restore_normal_status!(app)
        app.info_text[] = mode == :manual ?
            "Manual mode selected; ARM at zero, then use ↑/↓" :
            "Closed-loop mode selected; enter a target RPM, then ARM"
    catch error
        app.status_text[] = "Motor command error"
        app.info_text[] = sprint(showerror, error)
    finally
        app.motor_busy = false
        _update_motor_text!(app)
    end
    return nothing
end

function set_target_rpm!(app::WhirlApp, text::AbstractString)
    target = try
        parse_target_rpm(text, app.motor_profile)
    catch error
        app.status_text[] = "Invalid target"
        app.info_text[] = sprint(showerror, error)
        return nothing
    end
    app.motor_busy && return nothing
    app.motor_busy = true
    try
        if !app.demo
            _motor_device_available(app) || throw(HelicDAQ.DeviceError("connect before setting a target"))
            app.device[:target_coeffs] = _target_coefficients(app.device, target)
        end
        app.target_rpm = target
        _restore_normal_status!(app)
        app.info_text[] = @sprintf("Target set to %.0f RPM", target)
    catch error
        app.status_text[] = "Motor command error"
        app.info_text[] = sprint(showerror, error)
    finally
        app.motor_busy = false
        _update_motor_text!(app)
    end
    return nothing
end

function arm_motor!(app::WhirlApp)
    app.running || begin
        app.info_text[] = "Start live acquisition before arming the motor"
        return nothing
    end
    app.motor_busy && return nothing
    if app.motor_mode == :manual && app.manual_throttle != 0.0f0
        app.info_text[] = "Manual throttle must be 0% before arming"
        return nothing
    elseif app.motor_mode == :speed && app.target_rpm == 0.0f0
        app.info_text[] = "Enter a non-zero closed-loop target before arming"
        return nothing
    end
    app.motor_busy = true
    try
        if app.demo
            app.armed = true
            app.tripped = false
        else
            app.device[:arm] = UInt32(1)
            _sync_safety_state!(app; report_trip = false)
            app.armed && !app.tripped || throw(HelicDAQ.DeviceError("MCU did not enter the armed state"))
        end
        _restore_normal_status!(app)
        app.info_text[] = "Motor armed; Space or STOP / DISARM stops immediately"
    catch error
        app.armed = false
        app.status_text[] = "Arm failed"
        app.info_text[] = sprint(showerror, error)
    finally
        app.motor_busy = false
        _update_motor_text!(app)
    end
    return nothing
end

function adjust_manual_throttle!(app::WhirlApp, direction::Integer)
    app.running && app.armed && !app.tripped && app.motor_mode == :manual || return nothing
    now_s = time()
    now_s - app.last_motor_command_s >= MOTOR_COMMAND_INTERVAL_SECONDS || return nothing
    app.motor_busy && return nothing
    app.motor_busy = true
    app.last_motor_command_s = now_s
    next_throttle = manual_step(
        app.manual_throttle,
        direction;
        step = app.motor_profile.manual_step_throttle,
        upper = app.motor_profile.manual_max_throttle,
    )
    try
        !app.demo && (app.device[:ctrl_manual] = next_throttle)
        app.manual_throttle = next_throttle
        app.info_text[] = "Manual throttle $(_format_throttle(next_throttle, app.motor_profile))"
    catch error
        app.status_text[] = "Motor command error"
        app.info_text[] = sprint(showerror, error)
    finally
        app.motor_busy = false
        _update_motor_text!(app)
    end
    return nothing
end

function align_servos!(app::WhirlApp)
    app.running || begin
        app.info_text[] = "Start live acquisition before aligning the servos"
        return nothing
    end
    app.servo_online || begin
        app.info_text[] = "Both servo IDs must be online before alignment"
        return nothing
    end
    app.servo_busy && return nothing
    app.servo_busy = true
    try
        if !app.demo
            _motor_device_available(app) ||
                throw(HelicDAQ.DeviceError("servo control link is not connected"))
            app.device[:servo_align] = UInt32(1)
        end
        app.servo_offset_degrees = 0.0f0
        app.servo_enabled = true
        app.servo_aligned = app.demo
        if app.demo
            app.servo_torque_enabled = true
            app.servo_position_degrees = 0.0f0
            app.servo2_position_degrees = 0.0f0
        end
        app.info_text[] =
            "Aligning both servos to 180°; keep the U-shaped linkage detached until ALIGNED"
    catch error
        app.status_text[] = "Servo alignment error"
        app.info_text[] = sprint(showerror, error)
    finally
        app.servo_busy = false
        _update_servo_text!(app)
    end
    return nothing
end

function command_fast_servo_target!(app::WhirlApp, text)
    app.running || begin
        app.info_text[] = "Start live acquisition before commanding the servos"
        return nothing
    end
    app.servo_online || begin
        app.info_text[] = "Both servo IDs must be online before a fast move"
        return nothing
    end
    app.servo_aligned || begin
        app.info_text[] = "Press ALIGN BOTH and wait for ALIGNED before a fast move"
        return nothing
    end
    target = try
        parse_servo_target(
            text,
            SERVO_MIN_OFFSET_DEGREES,
            SERVO_MAX_OFFSET_DEGREES,
        )
    catch error
        app.status_text[] = "Servo target error"
        app.info_text[] = sprint(showerror, error)
        return nothing
    end
    app.servo_busy && return nothing
    app.servo_busy = true
    try
        if !app.demo
            _motor_device_available(app) ||
                throw(HelicDAQ.DeviceError("servo control link is not connected"))
            # One edge-triggered parameter carries both the target and maximum
            # motion profile, so no stale target can run at maximum speed.
            app.device[:servo_fast_target_deg] = target
        end
        app.servo_offset_degrees = target
        app.servo_enabled = true
        if app.demo
            app.servo_torque_enabled = true
            app.servo_position_degrees = target
            app.servo2_position_degrees = target
        end
        _restore_normal_status!(app)
        app.info_text[] = @sprintf(
            "FAST dual-servo target %+.1f° commanded; Space = immediate torque release",
            target,
        )
    catch error
        app.status_text[] = "Servo fast-command error"
        app.info_text[] = sprint(showerror, error)
    finally
        app.servo_busy = false
        _update_servo_text!(app)
    end
    return nothing
end

function adjust_servo!(app::WhirlApp, direction::Integer)
    app.running || begin
        app.info_text[] = "Start live acquisition before controlling the servo"
        return nothing
    end
    app.servo_online || begin
        app.info_text[] = "Both servos must be online; check IDs 1/2, 6 V, and TTL-Bus wiring"
        return nothing
    end
    app.servo_aligned || begin
        app.info_text[] = "Press ALIGN BOTH and wait for ALIGNED before using J/K"
        return nothing
    end
    now_s = time()
    now_s - app.last_servo_command_s >= SERVO_COMMAND_INTERVAL_SECONDS || return nothing
    app.servo_busy && return nothing
    app.servo_busy = true
    app.last_servo_command_s = now_s
    target = servo_step(app.servo_offset_degrees, direction)
    try
        if !app.demo
            _motor_device_available(app) || throw(HelicDAQ.DeviceError("servo control link is not connected"))
            # Set the bounded goal before enabling torque, so the first key
            # press cannot pull the servo towards a stale power-up target.
            app.device[:servo_offset_deg] = target
            app.device[:servo_enable] = UInt32(1)
        end
        app.servo_offset_degrees = target
        app.servo_enabled = true
        app.demo && begin
            app.servo_torque_enabled = true
            app.servo_position_degrees = target
            app.servo2_position_degrees = target
        end
        app.info_text[] = @sprintf("Dual-servo target %+.1f° from aligned centre", target)
    catch error
        app.status_text[] = "Servo command error"
        app.info_text[] = sprint(showerror, error)
    finally
        app.servo_busy = false
        _update_servo_text!(app)
    end
    return nothing
end

function emergency_stop!(app::WhirlApp; report::Bool = true)
    # Let an in-flight arm or throttle request finish before issuing disarm;
    # otherwise an older request could arrive after the stop request.
    while app.motor_busy || app.servo_busy
        yield()
    end
    app.motor_busy = true
    app.servo_busy = true
    app.armed = false
    app.manual_throttle = 0.0f0
    app.target_rpm = 0.0f0
    app.motor_mode = :manual
    app.servo_enabled = false
    app.servo_torque_enabled = false
    app.servo_aligned = false
    _update_motor_text!(app)
    _update_servo_text!(app)
    errors = String[]
    if !app.demo && _motor_device_available(app)
        try
            # The first accepted write removes drive. The remaining writes
            # establish a zero-command state for any later re-arm.
            app.device[:arm] = UInt32(0)
            app.device[:ctrl_manual] = 0.0f0
            app.device[:ctrl_mode] = MANUAL_MODE
            app.device[:target_coeffs] = _target_coefficients(app.device, 0.0f0)
            _sync_safety_state!(app; report_trip = false)
        catch error
            push!(errors, "motor: $(sprint(showerror, error))")
        end
        try
            app.device[:servo_enable] = UInt32(0)
        catch error
            push!(errors, "servo: $(sprint(showerror, error))")
        end
    else
        app.tripped = false
        app.safety_flags = UInt32(0)
    end
    app.motor_busy = false
    app.servo_busy = false
    message = isempty(errors) ?
        "Motor disarmed, commands cleared, and servo torque released" :
        "Stop link error ($(join(errors, "; "))); MCU servo lease expires automatically"
    report && (app.info_text[] = message)
    return nothing
end

function _servo_capture_sample(app::WhirlApp)
    pair_online = app.servo_online &&
        app.servo_state & SERVO_STATE_PAIR_ONLINE == SERVO_STATE_PAIR_ONLINE
    pair_online || return ZERO_SERVO_CAPTURE_SAMPLE
    return ServoCaptureSample(
        app.servo_position_degrees,
        app.servo2_position_degrees,
        app.servo_offset_degrees,
        app.servo_temperature_c,
        app.servo_voltage_v,
        app.servo_state,
    )
end

function _append_sample_locked!(
        app::WhirlApp,
        sample_index::UInt64,
        sample::PlotSample,
        servo::ServoCaptureSample,
    )
    if !isnothing(app.capture)
        writer = app.capture
        try
            println(
                writer.io,
                sample.time_s,
                ',',
                sample_index,
                ',',
                sample.pitch_degrees,
                ',',
                sample.yaw_degrees,
                ',',
                sample.adc0_voltage,
                ',',
                sample.wind_valid ? 1 : 0,
                ',',
                sample.wind_speed_mps,
                ',',
                sample.rpm,
                ',',
                sample.rpm_target,
                ',',
                sample.esc_throttle,
                ',',
                sample.ctrl_saturated,
                ',',
                servo.servo1_angle_degrees,
                ',',
                servo.servo2_angle_degrees,
                ',',
                servo.target_degrees,
                ',',
                servo.temperature_c,
                ',',
                servo.voltage_v,
                ',',
                servo.state,
            )
            writer.row_count += 1
            current_ns = UInt64(time_ns())
            flush_interval_ns = UInt64(round(CAPTURE_FLUSH_SECONDS * 1.0e9))
            if current_ns - writer.last_flush_ns >= flush_interval_ns
                flush(writer.io)
                writer.last_flush_ns = current_ns
            end
        catch error
            throw(CaptureError("could not append to $(writer.partial_path): $(sprint(showerror, error))"))
        end
    end
    push!(app.plot_buffer, sample)
    app.total_samples += 1
    app.latest_ctrl_saturated = sample.ctrl_saturated
    return nothing
end

function append_packet!(app::WhirlApp, header, values)
    size(values, 2) == length(WHIRL_SOURCES) ||
        throw(ArgumentError("expected $(length(WHIRL_SOURCES)) whirl sources, received $(size(values, 2))"))
    lock(app.capture_lock) do
        servo = _servo_capture_sample(app)
        packet_elapsed_s =
            size(values, 1) * Float64(header.decimation) / app.sample_rate
        wind = update_wind_speed!(
            app.wind_estimator,
            @view(values[:, 3]),
            packet_elapsed_s,
        )
        for row in axes(values, 1)
            offset = UInt32(mod(UInt64(row - 1) * UInt64(header.decimation), UInt64(1) << 32))
            extended = _record_index!(app, header.first_index + offset)
            pitch = 360.0f0 * values[row, 1]
            yaw = 360.0f0 * values[row, 2]
            adc0_voltage = values[row, 3]
            wind_valid = wind.valid && isfinite(adc0_voltage) &&
                WIND_SENSOR_MIN_VOLTAGE <= adc0_voltage <= WIND_SENSOR_MAX_VOLTAGE
            isnothing(app.pitch_zero_degrees) && (app.pitch_zero_degrees = pitch)
            isnothing(app.yaw_zero_degrees) && (app.yaw_zero_degrees = yaw)
            time_s = (extended - app.first_index) / app.sample_rate
            _append_sample_locked!(
                app,
                extended,
                PlotSample(
                    time_s,
                    _zero_relative_angle(pitch, app.pitch_zero_degrees),
                    _zero_relative_angle(yaw, app.yaw_zero_degrees),
                    adc0_voltage,
                    wind_valid,
                    wind.speed_mps,
                    values[row, 4],
                    values[row, 5],
                    values[row, 6],
                    values[row, 7],
                ),
                servo,
            )
        end
    end
    app.dropped = header.dropped
    isnothing(app.receiver) || (app.lost_packets = app.receiver.lost_packets)
    return nothing
end

function append_demo_chunk!(app::WhirlApp)
    count = max(1, round(Int, 0.02 * app.sample_rate / app.decimation))
    lock(app.capture_lock) do
        servo = _servo_capture_sample(app)
        for _ in 1:count
            index = app.demo_index
            time_s = index / app.sample_rate
            # Ramp away from the sampled zero before settling into a slightly
            # distorted ellipse, so demo mode exercises the orbit display.
            envelope = min(1.0, time_s / 0.5)
            pitch = 45 + 3.2 * envelope * sinpi(4 * time_s)
            yaw = 120 + envelope * (2.2 * sinpi(4 * time_s + 0.55) + 0.35 * sinpi(8 * time_s))
            target = app.motor_mode == :speed && app.armed ? app.target_rpm : 0.0f0
            speed = target > 0 ? target + 120 * sinpi(1.7 * time_s) : 0.0
            wind_speed = 5.0 + 0.18 * sinpi(0.32 * time_s)
            throttle = app.armed ? app.manual_throttle : 0.0f0
            if app.motor_mode == :speed && app.armed
                throttle = clamp(target / 6_000, 0, 1)
            end
            isnothing(app.pitch_zero_degrees) && (app.pitch_zero_degrees = Float32(pitch))
            isnothing(app.yaw_zero_degrees) && (app.yaw_zero_degrees = Float32(yaw))
            _append_sample_locked!(
                app,
                index,
                PlotSample(
                    time_s,
                    _zero_relative_angle(Float32(pitch), app.pitch_zero_degrees),
                    _zero_relative_angle(Float32(yaw), app.yaw_zero_degrees),
                    Float32(wind_speed / WIND_SENSOR_METRES_PER_SECOND_PER_VOLT),
                    true,
                    Float32(wind_speed),
                    Float32(speed),
                    Float32(target),
                    0.0f0,
                    Float32(throttle),
                ),
                servo,
            )
            app.demo_index += UInt64(app.decimation)
        end
    end
    return nothing
end

function _check_whirl_device(device::HelicDAQ.Device)
    experiment = try
        String(device[:experiment])
    catch error
        error isa HelicDAQ.DeviceError ? "unknown" : rethrow()
    end
    experiment == "whirl-rig" ||
        throw(HelicDAQ.DeviceError("connected experiment is '$experiment', expected 'whirl-rig'"))
    available = Set(source.name for source in device.sources)
    missing = [String(source) for source in WHIRL_SOURCES if String(source) ∉ available]
    isempty(missing) ||
        throw(HelicDAQ.DeviceError("firmware is missing sources: $(join(missing, ", "))"))
    required_parameters = (
        :arm,
        :safety,
        :ctrl_mode,
        :ctrl_manual,
        :ctrl_kp,
        :ctrl_ki,
        :ctrl_ramp,
        :target_coeffs,
        :servo_offset_deg,
        :servo_enable,
        :servo_align,
        :servo_limits_deg,
        :servo_fast_target_deg,
        :servo_state,
        :servo_position_deg,
        :servo2_position_deg,
        :servo_voltage_v,
        :servo_temperature_c,
        :servo_status,
    )
    missing_parameters = [
        String(name) for name in required_parameters if !haskey(device.parameter_by_name, String(name))
    ]
    isempty(missing_parameters) || throw(
        HelicDAQ.DeviceError(
            "firmware is missing control parameters: $(join(missing_parameters, ", "))",
        ),
    )
    return nothing
end

function start_receiving!(app::WhirlApp)
    (app.running || app.busy) && return nothing
    app.busy = true
    app.session += 1
    session = app.session
    app.status_text[] = app.demo ? "Starting demo…" : "Connecting…"
    app.info_text[] = app.demo ? "Generating synthetic whirl data" : "Opening TCP control and UDP stream"
    try
        if app.demo
            initialise_motor_control!(app)
            initialise_servo_control!(app)
            writer = _start_capture!(app)
            app.running = true
            app.status_text[] = "Receiving · DEMO"
            app.info_text[] = "Synthetic 2 kHz source; recording to $(writer.partial_path)"
            app.busy = false
            @async demo_loop!(app, session)
            return nothing
        end

        if isnothing(app.device) || !isopen(app.device)
            app.device = HelicDAQ.Device(app.host; timeout = 3.0)
        end
        _check_whirl_device(app.device)
        initialise_motor_control!(app)
        initialise_servo_control!(app)
        device_status = HelicDAQ.status(app.device)
        app.sample_rate = Float64(device_status.sample_rate)
        _resize_plot_buffer!(
            app.plot_buffer,
            _plot_buffer_capacity(
                app.sample_rate,
                app.decimation,
                max(app.window_seconds, FFT_WINDOW_SECONDS),
            ),
        )
        configure_stream!(app.device, WHIRL_SOURCES; decimation = app.decimation, count = 0)
        receiver = HelicDAQ.StreamReceiver(; port = 0, timeout = STREAM_TIMEOUT_SECONDS)
        app.receiver = receiver
        HelicDAQ.prime!(receiver, app.host)
        if session != app.session
            _close_receiver!(app)
            _close_device!(app)
            app.busy = false
            return nothing
        end
        start_stream!(app.device, receiver.port)
        if session != app.session
            try
                stop_stream!(app.device)
            finally
                _close_receiver!(app)
                _close_device!(app)
                app.busy = false
            end
            return nothing
        end
        writer = _start_capture!(app)
        app.running = true
        if app.tripped
            app.status_text[] = "Motor safety trip"
            app.info_text[] =
                "MCU connected with a latched output trip; inspect feedback and overspeed diagnostics before re-arming."
        else
            app.status_text[] = "Receiving · LIVE"
            app.info_text[] =
                "$(app.sample_rate) Hz firmware · decimation $(app.decimation) · recording to $(writer.partial_path)"
        end
        app.busy = false
        @async receive_loop!(app, session)
        @async keepalive_loop!(app, session)
    catch error
        app.running = false
        app.busy = false
        app.armed = false
        app.servo_online = false
        app.servo_enabled = false
        app.servo_torque_enabled = false
        app.servo_aligned = false
        app.servo_state = UInt32(0)
        _update_motor_text!(app)
        _update_servo_text!(app)
        _close_receiver!(app)
        _close_device!(app)
        partial_path = _close_partial_capture!(app)
        app.status_text[] = "Connection error"
        suffix = isnothing(partial_path) ? "" : "; partial capture kept at $partial_path"
        app.info_text[] = "$(sprint(showerror, error))$suffix"
    end
    return nothing
end

function keepalive_loop!(app::WhirlApp, session::UInt64)
    while app.running && session == app.session
        sleep(CONTROL_STATE_POLL_SECONDS)
        app.running && session == app.session || break
        try
            _sync_safety_state!(app)
            _sync_servo_state!(app)
        catch error
            app.running && session == app.session || break
            if error isa CaptureError
                _stop_for_capture_error!(app, error)
                break
            end
            app.running = false
            app.armed = false
            app.servo_online = false
            app.servo_enabled = false
            app.servo_torque_enabled = false
            app.servo_aligned = false
            app.servo_state = UInt32(0)
            _update_motor_text!(app)
            _update_servo_text!(app)
            app.status_text[] = "Control error"
            app.info_text[] = "Control heartbeat failed: $(sprint(showerror, error))"
            _close_receiver!(app)
            _close_device!(app)
            try
                _finalize_capture!(app)
            catch capture_error
                app.info_text[] *= "; $(sprint(showerror, capture_error))"
            end
            break
        end
    end
    return nothing
end

function demo_loop!(app::WhirlApp, session::UInt64)
    while app.running && session == app.session
        try
            append_demo_chunk!(app)
        catch error
            if error isa CaptureError
                _stop_for_capture_error!(app, error)
                break
            end
            rethrow(error)
        end
        sleep(0.02)
    end
    return nothing
end

function _restart_stream!(app::WhirlApp, session::UInt64, attempt::Int)
    app.status_text[] = "Reconnecting…"
    app.info_text[] = "No packet for $(STREAM_TIMEOUT_SECONDS) s; restart $attempt/$MAX_STREAM_RESTARTS"
    if isnothing(app.device) || !isopen(app.device)
        throw(HelicDAQ.DeviceError("control connection closed during stream restart"))
    end
    stop_stream!(app.device)
    _close_receiver!(app)
    session == app.session || return false
    receiver = HelicDAQ.StreamReceiver(; port = 0, timeout = STREAM_TIMEOUT_SECONDS)
    app.receiver = receiver
    HelicDAQ.prime!(receiver, app.host)
    start_stream!(app.device, receiver.port)
    app.status_text[] = "Receiving · LIVE"
    app.info_text[] = "Stream recovered automatically · decimation $(app.decimation)"
    return true
end

function receive_loop!(app::WhirlApp, session::UInt64)
    restart_attempts = 0
    while app.running && session == app.session
        try
            header, values = HelicDAQ.receive(app.receiver)
            session == app.session || break
            append_packet!(app, header, values)
            restart_attempts = 0
        catch error
            if error isa HelicDAQ.StreamTimeout && restart_attempts < MAX_STREAM_RESTARTS
                restart_attempts += 1
                try
                    _restart_stream!(app, session, restart_attempts) || break
                    continue
                catch restart_error
                    error = restart_error
                end
            end
            app.running && session == app.session || break
            if error isa CaptureError
                _stop_for_capture_error!(app, error)
                break
            end
            app.running = false
            app.armed = false
            _update_motor_text!(app)
            app.status_text[] = "Stream error"
            app.info_text[] = sprint(showerror, error)
            _close_receiver!(app)
            _close_device!(app)
            try
                result = _finalize_capture!(app)
                isnothing(result) || (app.info_text[] *= "; saved $(result.rows) rows to $(result.path)")
            catch capture_error
                app.info_text[] *= "; $(sprint(showerror, capture_error))"
            end
            break
        end
    end
    return nothing
end

function pause_receiving!(app::WhirlApp)
    (!app.running && !app.busy) && return nothing
    app.session += 1
    was_running = app.running
    emergency_stop!(app; report = false)
    app.running = false
    app.busy = false
    if !app.demo && was_running && !isnothing(app.device) && isopen(app.device)
        try
            stop_stream!(app.device)
        catch error
            app.info_text[] = "Paused; control stop reported: $(sprint(showerror, error))"
            _close_device!(app)
        end
    end
    _close_receiver!(app)
    try
        result = _finalize_capture!(app)
        app.status_text[] = "Paused"
        app.info_text[] = isnothing(result) ?
            "Motor disarmed; Start begins a new disk recording" :
            "Motor disarmed; saved $(result.rows) samples to $(result.path)"
    catch error
        app.status_text[] = "Paused · save error"
        app.info_text[] = sprint(showerror, error)
    end
    return nothing
end

function clear_data!(app::WhirlApp)
    empty!(app.plot_buffer)
    app.latest_ctrl_saturated = 0.0f0
    reset!(app.wind_estimator)
    if !app.running && isnothing(app.capture)
        app.pitch_zero_degrees = nothing
        app.yaw_zero_degrees = nothing
        app.first_index = nothing
        app.previous_raw_index = nothing
        app.index_wraps = 0
        app.demo_index = 0
        app.total_samples = 0
        app.dropped = 0
        app.lost_packets = 0
    end
    app.plot_time[] = Float64[]
    app.plot_pitch_points[] = Point2f[]
    app.plot_yaw_points[] = Point2f[]
    app.plot_rpm_points[] = Point2f[]
    app.plot_target_points[] = Point2f[]
    app.plot_fft_pitch_points[] = Point2f[]
    app.plot_fft_yaw_points[] = Point2f[]
    app.plot_orbit_points[] = Point2f[]
    app.plot_orbit_current[] = Point2f[]
    app.last_fft_update_s = -Inf
    app.last_summary_update_s = -Inf
    app.wind_text[] = "— m/s"
    app.rpm_text[] = "— RPM"
    app.pitch_text[] = "— °"
    app.yaw_text[] = "— °"
    app.offset_text[] = "— °"
    app.advance_ratio_text[] = "—"
    ylims!(app.angle_axis, -ANGLE_MARGIN_DEGREES, ANGLE_MARGIN_DEGREES)
    ylims!(app.rpm_axis, 0, 6_500)
    xlims!(
        app.fft_axis,
        0,
        min(app.fft_max_frequency_hz, app.sample_rate / (2 * app.decimation)),
    )
    ylims!(app.fft_axis, 0, FFT_MINIMUM_AMPLITUDE_DEGREES)
    xlims!(app.orbit_axis, -ORBIT_MINIMUM_EXTENT_DEGREES, ORBIT_MINIMUM_EXTENT_DEGREES)
    ylims!(app.orbit_axis, -ORBIT_MINIMUM_EXTENT_DEGREES, ORBIT_MINIMUM_EXTENT_DEGREES)
    app.status_text[] = app.running ? app.status_text[] : "Idle"
    app.info_text[] = app.running ?
        "Plot window cleared; disk recording continues unchanged" :
        "Plot window and session counters cleared; saved CSV files are unchanged"
    return nothing
end

function _default_save_path(
        directory = CAPTURE_DIRECTORY;
        timestamp = now(),
    )
    stem = "whirl_capture_$(Dates.format(timestamp, "yyyymmdd_HHMMSS_sss"))"
    path = joinpath(directory, "$stem.csv")
    suffix = 2
    while ispath(path) || ispath("$path.partial")
        path = joinpath(directory, "$(stem)_$suffix.csv")
        suffix += 1
    end
    return path
end

function _normalise_csv_path(path::AbstractString)
    expanded = abspath(expanduser(strip(path)))
    lowercase_path = lowercase(expanded)
    if endswith(lowercase_path, ".csv.partial")
        return chop(expanded; tail = length(".partial"))
    elseif endswith(lowercase_path, ".csv")
        return expanded
    end
    return "$expanded.csv"
end

function _numbered_path(path::AbstractString, suffix::Integer)
    stem, extension = splitext(path)
    return "$(stem)_$suffix$extension"
end

function _unused_path(path::AbstractString; conflicts = path -> ispath(path))
    candidate = String(path)
    suffix = 2
    while conflicts(candidate)
        candidate = _numbered_path(path, suffix)
        suffix += 1
    end
    return candidate
end

function _requested_save_path(app::WhirlApp)
    isnothing(app.save_path) && return nothing
    requested = app.save_path.stored_string[]
    isnothing(requested) && return nothing
    stripped = strip(requested)
    return isempty(stripped) ? nothing : _normalise_csv_path(stripped)
end

function _next_capture_path(app::WhirlApp)
    requested = _requested_save_path(app)
    if isnothing(requested)
        return _default_save_path(app.capture_directory)
    end
    return _unused_path(
        requested;
        conflicts = path -> ispath(path) || ispath("$path.partial"),
    )
end

function _open_capture_locked!(app::WhirlApp)
    isnothing(app.capture) || throw(ArgumentError("a capture file is already open"))
    final_path = _next_capture_path(app)
    partial_path = "$final_path.partial"
    mkpath(dirname(final_path))
    ispath(final_path) && throw(ArgumentError("capture already exists: $final_path"))
    ispath(partial_path) && throw(ArgumentError("partial capture already exists: $partial_path"))
    io = open(partial_path, "w")
    try
        println(io, CAPTURE_HEADER)
        flush(io)
    catch error
        close(io)
        rethrow(error)
    end
    app.capture = CaptureWriter(partial_path, final_path, io, UInt64(0), UInt64(time_ns()))
    return app.capture
end

function _start_capture!(app::WhirlApp)
    return lock(app.capture_lock) do
        _open_capture_locked!(app)
    end
end

function _file_ends_with_newline(path::AbstractString)
    return open(path, "r") do io
        seekend(io)
        isempty = iszero(position(io))
        isempty && return false
        seek(io, position(io) - 1)
        return read(io, UInt8) == UInt8('\n')
    end
end

function _validate_closed_capture(writer::CaptureWriter)
    open(writer.partial_path, "r") do io
        eof(io) && throw(ArgumentError("partial capture is empty"))
        readline(io) == CAPTURE_HEADER || throw(ArgumentError("partial capture has an unexpected header"))
    end
    _file_ends_with_newline(writer.partial_path) ||
        throw(ArgumentError("partial capture does not end with a complete row"))
    return nothing
end

function _finalize_capture_locked!(app::WhirlApp)
    writer = app.capture
    isnothing(writer) && return nothing
    app.capture = nothing
    try
        flush(writer.io)
        close(writer.io)
        _validate_closed_capture(writer)
        ispath(writer.final_path) && throw(ArgumentError("capture already exists: $(writer.final_path)"))
        mv(writer.partial_path, writer.final_path)
    catch error
        isopen(writer.io) && close(writer.io)
        throw(CaptureError("could not finalise $(writer.partial_path): $(sprint(showerror, error))"))
    end
    return (; path = writer.final_path, rows = writer.row_count)
end

function _finalize_capture!(app::WhirlApp)
    return lock(app.capture_lock) do
        _finalize_capture_locked!(app)
    end
end

function _close_partial_capture!(app::WhirlApp)
    return lock(app.capture_lock) do
        writer = app.capture
        isnothing(writer) && return nothing
        app.capture = nothing
        try
            flush(writer.io)
        catch
        end
        try
            isopen(writer.io) && close(writer.io)
        catch
        end
        return writer.partial_path
    end
end

function _capture_field_count(header::AbstractString)
    header == CAPTURE_HEADER && return 17
    header == DIAGNOSTIC_WIND_MOTOR_CAPTURE_HEADER && return 11
    header == WIND_SERVO_CAPTURE_HEADER && return 15
    header == WIND_MOTOR_CAPTURE_HEADER && return 9
    header == SERVO_CAPTURE_HEADER && return 14
    header == MOTOR_CAPTURE_HEADER && return 8
    return nothing
end

function _capture_row_index(line::AbstractString, field_count::Integer = 17)
    fields = split(line, ','; keepempty = true)
    length(fields) == field_count || return nothing
    isnothing(tryparse(Float64, fields[1])) && return nothing
    sample_index = tryparse(UInt64, fields[2])
    isnothing(sample_index) && return nothing
    for index in 3:field_count
        parser = field_count in (14, 15, 17) && index == field_count ? UInt32 : Float32
        isnothing(tryparse(parser, fields[index])) && return nothing
    end
    return sample_index
end

function recover_partial_capture!(partial_path::AbstractString)
    path = abspath(partial_path)
    endswith(lowercase(path), ".csv.partial") ||
        throw(ArgumentError("not a .csv.partial file: $path"))
    isfile(path) || throw(ArgumentError("partial capture does not exist: $path"))
    recovered_base = "$(chop(path; tail = length(".csv.partial")))_recovered.csv"
    recovered_path = _unused_path(recovered_base)
    archive_path = _unused_path("$path.original")
    temporary_path = "$recovered_path.recovering"
    complete_ending = _file_ends_with_newline(path)
    rows = UInt64(0)
    discarded_tail = false
    previous_index = nothing
    try
        open(path, "r") do input
            eof(input) && throw(ArgumentError("partial capture is empty"))
            header = readline(input)
            field_count = _capture_field_count(header)
            isnothing(field_count) &&
                throw(ArgumentError("partial capture has an unexpected header"))
            open(temporary_path, "w") do output
                println(output, header)
                while !eof(input)
                    line = readline(input)
                    if eof(input) && !complete_ending
                        discarded_tail = true
                        break
                    end
                    sample_index = _capture_row_index(line, field_count)
                    if isnothing(sample_index) ||
                            (!isnothing(previous_index) && sample_index <= previous_index)
                        discarded_tail = true
                        break
                    end
                    println(output, line)
                    rows += 1
                    previous_index = sample_index
                    iszero(rows % 100_000) && yield()
                end
                flush(output)
            end
        end
        rows > 0 || throw(ArgumentError("partial capture contains no complete data rows"))
        mv(temporary_path, recovered_path)
        mv(path, archive_path)
    catch
        ispath(temporary_path) && rm(temporary_path)
        rethrow()
    end
    return (;
        source = path,
        recovered = recovered_path,
        original = archive_path,
        rows,
        discarded_tail,
    )
end

function _partial_capture_paths(directory::AbstractString; excluded = Set{String}())
    isdir(directory) || return String[]
    return sort!(
        [
            abspath(path) for path in readdir(directory; join = true) if
                endswith(lowercase(path), ".csv.partial") && abspath(path) ∉ excluded
        ],
    )
end

function recover_partial_captures!(app::WhirlApp)
    requested = _requested_save_path(app)
    directories = Set([app.capture_directory])
    isnothing(requested) || push!(directories, dirname(requested))
    excluded = Set{String}()
    isnothing(app.capture) || push!(excluded, abspath(app.capture.partial_path))
    paths = reduce(vcat, [_partial_capture_paths(directory; excluded) for directory in directories]; init = String[])
    isempty(paths) && begin
        app.info_text[] = "No recoverable .csv.partial files found"
        return nothing
    end
    results = NamedTuple[]
    failures = Pair{String, String}[]
    for path in paths
        try
            push!(results, recover_partial_capture!(path))
        catch error
            push!(failures, path => sprint(showerror, error))
        end
    end
    recovered_rows = sum(result.rows for result in results; init = UInt64(0))
    message = "Recovered $(length(results)) file(s), $recovered_rows rows; original bytes kept as .partial.original"
    isempty(failures) || (message *= "; $(length(failures)) file(s) could not be recovered")
    app.info_text[] = message
    return (; results, failures)
end

function save_csv!(app::WhirlApp)
    result = try
        lock(app.capture_lock) do
            writer = app.capture
            isnothing(writer) && return (; state = :missing, saved = nothing, next_writer = nothing)
            iszero(writer.row_count) && return (; state = :empty, saved = nothing, next_writer = nothing)
            saved = _finalize_capture_locked!(app)
            next_writer = app.running ? _open_capture_locked!(app) : nothing
            return (; state = :saved, saved, next_writer)
        end
    catch error
        _stop_for_capture_error!(app, error)
        return nothing
    end
    if result.state == :missing
        app.info_text[] = "No active recording to save"
        return nothing
    elseif result.state == :empty
        app.info_text[] = "The active recording has no samples yet"
        return nothing
    end
    if isnothing(result.next_writer)
        app.info_text[] = "Saved $(result.saved.rows) samples to $(result.saved.path)"
    else
        app.info_text[] =
            "Saved $(result.saved.rows) samples to $(result.saved.path); recording continues in $(result.next_writer.partial_path)"
    end
    _restore_normal_status!(app)
    return result.saved.path
end

function _wind_speed_text(speed_mps, valid)
    return valid ? @sprintf("%.2f m/s", speed_mps) : @sprintf("(HOLD) %.2f m/s", speed_mps)
end

"""Parse a positive, finite propeller diameter expressed in inches."""
function parse_propeller_diameter(text)
    value = tryparse(Float64, strip(String(text)))
    isnothing(value) && throw(ArgumentError("enter a numeric propeller diameter in inches"))
    isfinite(value) || throw(ArgumentError("propeller diameter must be finite"))
    value > 0 || throw(ArgumentError("propeller diameter must be greater than zero"))
    return value
end

"""Return the resultant small-angle offset from the pitch and yaw components."""
total_offset_degrees(pitch_degrees::Real, yaw_degrees::Real) =
    hypot(Float64(pitch_degrees), Float64(yaw_degrees))

"""
Calculate propeller advance ratio `J = V / (nD)`.

Wind speed is in metres per second, rotor speed is in RPM, and diameter is in
inches. `nothing` is returned while the rotor is stopped or for non-finite
telemetry, because the ratio is then undefined.
"""
function calculate_advance_ratio(wind_speed_mps::Real, rpm::Real, diameter_inches::Real)
    values = (wind_speed_mps, rpm, diameter_inches)
    all(isfinite, values) || return nothing
    rpm > 0 || return nothing
    diameter_inches > 0 || return nothing
    revolutions_per_second = Float64(rpm) / 60
    diameter_metres = Float64(diameter_inches) * INCHES_TO_METRES
    return Float64(wind_speed_mps) / (revolutions_per_second * diameter_metres)
end

function _update_live_readouts!(app::WhirlApp, latest::PlotSample)
    _set_if_changed!(
        app.wind_text,
        _wind_speed_text(latest.wind_speed_mps, latest.wind_valid),
    )
    _set_if_changed!(app.rpm_text, @sprintf("%.0f RPM", latest.rpm))
    _set_if_changed!(app.pitch_text, @sprintf("%+.2f°", latest.pitch_degrees))
    _set_if_changed!(app.yaw_text, @sprintf("%+.2f°", latest.yaw_degrees))
    _set_if_changed!(
        app.offset_text,
        @sprintf("%.2f°", total_offset_degrees(latest.pitch_degrees, latest.yaw_degrees)),
    )
    ratio = isnothing(app.propeller_diameter_inches) || !latest.wind_valid ? nothing :
        calculate_advance_ratio(
            latest.wind_speed_mps,
            latest.rpm,
            app.propeller_diameter_inches,
        )
    _set_if_changed!(
        app.advance_ratio_text,
        isnothing(ratio) ? "—" : @sprintf("%.3f", ratio),
    )
    return nothing
end

function set_propeller_diameter!(app::WhirlApp, text)
    diameter = try
        parse_propeller_diameter(text)
    catch error
        app.status_text[] = "Invalid propeller diameter"
        app.info_text[] = sprint(showerror, error)
        return nothing
    end
    app.propeller_diameter_inches = diameter
    isempty(app.plot_buffer) || _update_live_readouts!(app, app.plot_buffer[end])
    _restore_normal_status!(app)
    app.info_text[] = @sprintf(
        "Propeller diameter set to %.3g in · advance ratio uses J = V / (nD)",
        diameter,
    )
    return diameter
end

function update_plots!(app::WhirlApp)
    current_time = time()
    update_summary = current_time - app.last_summary_update_s >= SUMMARY_REFRESH_SECONDS
    if update_summary
        capture_rows = lock(app.capture_lock) do
            isnothing(app.capture) ? UInt64(0) : app.capture.row_count
        end
        _set_if_changed!(
            app.stats_text,
            "Session $(app.total_samples) · file $capture_rows · device drops $(app.dropped) · UDP gaps $(app.lost_packets)",
        )
        app.last_summary_update_s = current_time
    end
    isempty(app.plot_buffer) && return nothing
    latest = app.plot_buffer[end]
    current_rpm = latest.rpm
    if update_summary
        _update_live_readouts!(app, latest)
    end
    rpm_extent = max(current_rpm, latest.rpm_target)
    _ylims_if_changed!(app.rpm_axis, _rpm_plot_limits(rpm_extent)...; atol = 25.0)
    cutoff = max(0.0, latest.time_s - app.window_seconds)
    first_visible = _plot_searchsortedfirst(app.plot_buffer, cutoff)
    visible_count = length(app.plot_buffer) - first_visible + 1
    stride = max(1, cld(visible_count, MAX_PLOT_POINTS))
    selection = collect(first_visible:stride:length(app.plot_buffer))
    selection[end] == length(app.plot_buffer) || push!(selection, length(app.plot_buffer))
    plot_pitch_points = Vector{Point2f}(undef, length(selection))
    plot_yaw_points = Vector{Point2f}(undef, length(selection))
    plot_rpm_points = Vector{Point2f}(undef, length(selection))
    plot_target_points = Vector{Point2f}(undef, length(selection))
    plot_orbit_points = Vector{Point2f}(undef, length(selection))
    for (output_index, buffer_index) in enumerate(selection)
        sample = app.plot_buffer[buffer_index]
        plot_pitch_points[output_index] = Point2f(sample.time_s, sample.pitch_degrees)
        plot_yaw_points[output_index] = Point2f(sample.time_s, sample.yaw_degrees)
        plot_rpm_points[output_index] = Point2f(sample.time_s, sample.rpm)
        plot_target_points[output_index] = Point2f(sample.time_s, sample.rpm_target)
        plot_orbit_points[output_index] = Point2f(sample.yaw_degrees, sample.pitch_degrees)
    end
    # A single point-vector observable keeps x/y lengths atomic for GLMakie's
    # asynchronous renderer and avoids the mismatch storm caused by separate
    # x and y observables.
    app.plot_pitch_points[] = plot_pitch_points
    app.plot_yaw_points[] = plot_yaw_points
    app.plot_rpm_points[] = plot_rpm_points
    app.plot_target_points[] = plot_target_points
    app.plot_orbit_points[] = plot_orbit_points
    app.plot_orbit_current[] = Point2f[(latest.yaw_degrees, latest.pitch_degrees)]
    _update_motor_text!(app)
    absolute_maximum = 0.0f0
    for index in first_visible:length(app.plot_buffer)
        sample = app.plot_buffer[index]
        absolute_maximum = max(
            absolute_maximum,
            abs(sample.pitch_degrees),
            abs(sample.yaw_degrees),
        )
    end
    angle_extent = absolute_maximum + ANGLE_MARGIN_DEGREES
    angle_lower, angle_upper = -Float64(angle_extent), Float64(angle_extent)
    _ylims_if_changed!(app.angle_axis, angle_lower, angle_upper; atol = 0.5)
    orbit_extent = max(
        ORBIT_MINIMUM_EXTENT_DEGREES,
        (1 + ORBIT_MARGIN_FRACTION) * absolute_maximum,
    )
    orbit_lower, orbit_upper = -Float64(orbit_extent), Float64(orbit_extent)
    _xlims_if_changed!(app.orbit_axis, orbit_lower, orbit_upper; atol = 0.1)
    _ylims_if_changed!(app.orbit_axis, orbit_lower, orbit_upper; atol = 0.1)
    right = max(app.window_seconds, latest.time_s)
    left = max(0.0, right - app.window_seconds)
    _xlims_if_changed!(app.angle_axis, left, right; atol = PLOT_REFRESH_SECONDS / 2)
    _xlims_if_changed!(app.rpm_axis, left, right; atol = PLOT_REFRESH_SECONDS / 2)
    update_fft!(app)
    return nothing
end

function _close_receiver!(app::WhirlApp)
    if !isnothing(app.receiver)
        isopen(app.receiver) && close(app.receiver)
        app.receiver = nothing
    end
    return nothing
end

function _close_device!(app::WhirlApp)
    if !isnothing(app.device)
        isopen(app.device) && close(app.device)
        app.device = nothing
    end
    return nothing
end

function _stop_for_capture_error!(app::WhirlApp, error)
    app.session += 1
    was_running = app.running
    app.running = false
    app.busy = false
    emergency_stop!(app; report = false)
    if !app.demo && was_running && !isnothing(app.device) && isopen(app.device)
        try
            stop_stream!(app.device)
        catch
        end
    end
    _close_receiver!(app)
    _close_device!(app)
    partial_path = _close_partial_capture!(app)
    app.status_text[] = "Capture error"
    suffix = isnothing(partial_path) ? "" : "; recoverable data kept at $partial_path"
    app.info_text[] = "$(sprint(showerror, error))$suffix"
    return nothing
end

function shutdown!(app::WhirlApp)
    app.session += 1
    emergency_stop!(app; report = false)
    app.running = false
    app.busy = false
    _close_receiver!(app)
    _close_device!(app)
    try
        _finalize_capture!(app)
    catch error
        _close_partial_capture!(app)
        app.status_text[] = "Shutdown save error"
        app.info_text[] = sprint(showerror, error)
    end
    return nothing
end

function parse_options(arguments)
    host = get(ENV, "HELIC_DAQ_HOST", DEFAULT_HOST)
    demo = false
    decimation = 1
    window_seconds = 10.0
    index = 1
    while index <= length(arguments)
        argument = arguments[index]
        if argument == "--demo"
            demo = true
        elseif argument in ("--host", "--decimation", "--window")
            index == length(arguments) && error("$argument requires a value")
            index += 1
            value = arguments[index]
            argument == "--host" && (host = value)
            argument == "--decimation" && (decimation = parse(Int, value))
            argument == "--window" && (window_seconds = parse(Float64, value))
        elseif argument in ("-h", "--help")
            println("Usage: julia --project=. src/gui.jl [--demo] [--host IP] [--decimation N] [--window SECONDS]")
            return nothing
        else
            error("unknown argument: $argument")
        end
        index += 1
    end
    decimation > 0 || error("--decimation must be positive")
    decimation <= typemax(UInt16) || error("--decimation must fit a UInt16")
    window_seconds > 0 || error("--window must be positive")
    return (; host, demo, decimation, window_seconds)
end

function plot_refresh_loop!(app::WhirlApp, figure)
    period_ns = round(UInt64, PLOT_REFRESH_SECONDS * 1.0e9)
    next_refresh_ns = time_ns()
    while events(figure).window_open[]
        update_plots!(app)
        next_refresh_ns += period_ns
        current_ns = time_ns()
        if next_refresh_ns > current_ns
            sleep((next_refresh_ns - current_ns) / 1.0e9)
        else
            # Drop a late frame instead of accumulating delay indefinitely.
            next_refresh_ns = current_ns
            yield()
        end
    end
    return nothing
end

function main(arguments = ARGS)
    options = parse_options(arguments)
    isnothing(options) && return nothing
    # The plot loop publishes at 40 Hz, so the renderer must be allowed to
    # consume frames faster than GLMakie's 30 FPS default.
    GLMakie.activate!(; framerate = GUI_RENDER_FRAMERATE, render_on_demand = true)
    app = WhirlApp(options.host, options.demo, options.decimation, options.window_seconds)
    figure = build_figure!(app)
    partials = _partial_capture_paths(app.capture_directory)
    isempty(partials) ||
        (app.info_text[] = "Found $(length(partials)) crash file(s); use Recover crash files to create checked CSV copies")
    screen = display(figure)
    # `window_open` is false until GLMakie creates the screen. Starting this
    # task before `display` can make it exit immediately, leaving live data in
    # memory without ever refreshing the plotted observables.
    @async plot_refresh_loop!(app, figure)
    wait(screen)
    shutdown!(app)
    return nothing
end

abspath(PROGRAM_FILE) == abspath(@__FILE__) && main()
