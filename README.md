# picoruby-kalman_filter

Position **and velocity** from a sensor that only reports position — for
[PicoRuby](https://github.com/picoruby/picoruby). Pure Ruby, `mrblib/` only.

A distance sensor says where something is, a few millimetres wrong each
time. Subtract two consecutive readings to get a speed and that error is
divided by the sample interval: 3 mm of noise at 200 Hz becomes 850 mm/s of
noise on the speed. The filters here track position and velocity together,
so each corrects the other.

| class | what it is |
|---|---|
| `KalmanFilter` | constant-velocity Kalman filter, one dimension. Works its gains out from two noise figures, coasts through missing readings, reports its own uncertainty |
| `AlphaBetaFilter` | the same tracker with the gains frozen — four multiplications a step, no covariance |

PicoRuby already ships `picoruby-iir_filter` and `picoruby-median_filter`.
Those clean up a value; neither gives its rate of change.

## Usage

```ruby
require 'kalman_filter'

# positions in mm, dt in seconds => velocity in mm/s
kf = KalmanFilter.new(dt: 0.005, measurement_sd: 3.0, accel_sd: 2000.0)

kf.update(431)        #=> 431.0   filtered position
kf.update(433)
kf.velocity           #=> mm/s
kf.velocity_sd        #=> how far to trust that, mm/s
kf.time_to(0)         #=> seconds until it reaches 0 at this speed, or nil

kf.predict            # no reading this tick: coast, uncertainty grows
```

`measurement_sd` is the sensor's noise. `accel_sd` is how hard the target
may accelerate — the one knob: raise it and the track follows a change of
speed sooner and passes more noise; lower it for a smoother, later answer.

```ruby
# Same behaviour once converged, a fraction of the arithmetic:
ab = AlphaBetaFilter.from_noise(dt: 0.005, measurement_sd: 3.0, accel_sd: 2000.0)
ab.update(431)
ab.velocity

# or pick the gains yourself
ab = AlphaBetaFilter.new(dt: 0.005, alpha: 0.17, beta: 0.015)
```

## API

| | `KalmanFilter` | `AlphaBetaFilter` |
|---|---|---|
| `.new` | `dt:, measurement_sd:, accel_sd:` | `dt:, alpha:, beta:` |
| `.from_noise(dt:, measurement_sd:, accel_sd:)` | — | steady-state gains for those figures |
| `#update(z)` | filtered position | filtered position |
| `#predict` | predicted position; `nil` before the first reading | same |
| `#position`, `#velocity` | yes | yes |
| `#position_sd`, `#velocity_sd` | yes | — |
| `#alpha`, `#beta` | gains of the last update | the fixed gains |
| `#time_to(target)` | seconds, or `nil` if not heading there or the velocity is within one `#velocity_sd` of zero | — |
| `#tracking?`, `#reset` | yes | yes |

## What it buys

A target moving at a steady 500 mm/s, read at 200 Hz with 3 mm of noise,
800 readings after settling (`test/kalman_filter_test.rb` runs the middle
row and requires the filter to be at least ten times better):

| `accel_sd` | speed error, differencing | speed error, filter | position error, raw → filter | alpha | beta |
|---|---|---|---|---|---|
| 500 | 888 mm/s | 5.5 mm/s | 3.07 → 0.72 mm | 0.087 | 0.0040 |
| 2000 | 888 mm/s | 17.0 mm/s | 3.07 → 1.08 mm | 0.167 | 0.0152 |
| 5000 | 888 mm/s | 32.9 mm/s | 3.07 → 1.33 mm | 0.251 | 0.0361 |

`velocity_sd` reads about twice those filter errors (11.6, 32.4, 63.5):
it budgets for the acceleration it was told to expect, and this target had
none.

The alpha and beta columns are what `KalmanFilter` converges to, and what
`AlphaBetaFilter.from_noise` computes directly; the test suite holds the
two equal to six places.

## Missing readings

A ToF sensor loses its target now and then and says so (the PONO TSD
series reports 50000). `predict` is for those ticks:

```ruby
d = tsd.read_distance(raw: true)
if d.nil? || d == TSD::OUT_OF_RANGE
  kf.predict
else
  kf.update(d)
end
```

Repeating the last good reading instead tells the filter the target
stopped, and the velocity sags toward zero for the length of the gap.

`example/approach_speed.rb` is that loop with a time-to-arrival readout.

## Not measured yet

- **On a board.** Everything above ran on the POSIX build. The arithmetic
  is Float; on the 32-bit R2P2 build a Float result may be a heap object,
  and a `KalmanFilter#update` makes a couple of dozen of them. Whether that
  matters at 200 Hz on an RP2350 has not been measured. `AlphaBetaFilter`
  makes about a third as many.
- **mruby/c (`femtoruby`).** Not tried.

## Build

```ruby
conf.gem github: 'yujiteshima/picoruby-kalman_filter', branch: 'main'
```

## Tests

```sh
ln -s "$PWD" ../picoruby/mrbgems/picoruby-kalman_filter
cd ../picoruby && rake "test:gems:picoruby[picoruby-kalman_filter]"
```

## License

MIT
