# Stream the raw GP28 optical-sensor level reported by the whirl-rig firmware.
# No reflective tape: 1. Reflective tape detected: 0.

import HelicDAQ

const DEFAULT_HOST = "192.168.1.238"
const STREAM_DECIMATION = 100

Base.exit_on_sigint(false)

function main(arguments = ARGS)
    length(arguments) <= 1 || error("usage: julia --project=. src/test_optical_sensor.jl [HOST]")
    host = isempty(arguments) ? DEFAULT_HOST : only(arguments)
    device = HelicDAQ.Device(host; timeout = 3.0)
    receiver = HelicDAQ.StreamReceiver(; port = 0, timeout = 3.0)
    started = false

    try
        haskey(device.source_by_name, "optical_level") || error(
            "MCU firmware does not expose optical_level; build and flash the updated whirl-rig firmware first",
        )
        HelicDAQ.prime!(receiver, host)
        HelicDAQ.configure_stream!(
            device,
            (:optical_level,);
            decimation = STREAM_DECIMATION,
            count = 0,
        )
        HelicDAQ.start_stream!(device, receiver.port)
        started = true
        println("Optical sensor on GP28 (Ctrl-C to stop):")
        previous = nothing
        while true
            _, values = HelicDAQ.receive(receiver)
            level = UInt32(round(values[end, 1]))
            level <= 1 || error("invalid optical_level value: $level")
            if level != previous
                println(level)
                flush(stdout)
                previous = level
            end
        end
    catch error
        error isa InterruptException || rethrow()
    finally
        started && isopen(device) && HelicDAQ.stop_stream!(device)
        isopen(receiver) && close(receiver)
        close(device)
    end
    return nothing
end

main()
