# How fast is it coming, and when does it get here?
#
# A TSD20 looking down a table at a toy car, a hand, a door. The filter
# turns 200 distances a second into a speed steady enough to read, and
# keeps the track going through the readings the sensor loses.
#
# Needs picoruby-pono_tsd and picoruby-kalman_filter in the build (wiring
# as in picoruby-pono_tsd's examples). Not run on a board yet.

RATE = 200

tsd = TSD.open(unit: :RP2040_UART0, txd_pin: 0, rxd_pin: 1)
tsd.start_ranging

# 3 mm of sensor noise; a hand or a toy can change speed by a few m/s^2.
kf = KalmanFilter.new(dt: 1.0 / RATE, measurement_sd: 3.0, accel_sd: 3000.0)

n = 0
lost = 0
loop do
  d = tsd.read_distance(raw: true)
  if d.nil? || d == TSD::OUT_OF_RANGE
    # No reading this tick: coast. After a quarter of a second of nothing
    # the target is gone, not hidden.
    lost += 1
    lost > RATE / 4 ? kf.reset : kf.predict
  else
    lost = 0
    kf.update(d)
  end

  n += 1
  next unless n % 20 == 0 && kf.tracking?   # ten lines a second

  eta = kf.time_to(0)
  puts "#{kf.position.round} mm  #{kf.velocity.round} mm/s" \
       "  +-#{kf.velocity_sd.round}" \
       "#{eta ? "  arrives in #{eta.round(2)} s" : ''}"
end
