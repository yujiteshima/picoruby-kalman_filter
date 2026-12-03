# Position and velocity out of position alone.
#
# A distance sensor says where something is, a few millimetres wrong each
# time. Subtracting consecutive readings to get a speed divides that error
# by the sample interval: 3 mm of noise at 200 Hz is 850 mm/s of noise on
# the speed. These two filters track position and velocity together and
# let each correct the other.
#
#   KalmanFilter     gains worked out from the noise figures, every step.
#                    Handles a missed reading (#predict) and tells you how
#                    sure it is (#position_sd, #velocity_sd).
#   AlphaBetaFilter  the same tracker with the gains frozen. Four
#                    multiplications a step, no covariance.
#
# Units are yours: if positions are millimetres and dt is seconds, then
# velocity is mm/s, measurement_sd is mm and accel_sd is mm/s^2.

# Constant-velocity Kalman filter in one dimension. State is position and
# velocity; what it does not model -- the target speeding up or slowing
# down -- is covered by accel_sd, the acceleration it should expect.
#
# Raise accel_sd and the filter follows manoeuvres faster and passes more
# noise; lower it and the output is smoother and lags a turn.
class KalmanFilter
  attr_reader :position, :velocity, :dt

  def initialize(dt:, measurement_sd:, accel_sd:)
    raise ArgumentError, "dt must be positive" unless dt > 0
    raise ArgumentError, "measurement_sd must be positive" unless measurement_sd > 0
    raise ArgumentError, "accel_sd must be positive" unless accel_sd > 0
    @dt = dt.to_f
    @r = measurement_sd.to_f * measurement_sd
    q = accel_sd.to_f * accel_sd
    dt2 = @dt * @dt
    # Process noise of a white acceleration held over one step.
    @q00 = q * dt2 * dt2 * 0.25
    @q01 = q * dt2 * @dt * 0.5
    @q11 = q * dt2
    reset
  end

  # Forget everything; the next #update starts a new track.
  def reset
    @position = nil
    @velocity = 0.0
    @p00 = 0.0
    @p01 = 0.0
    @p11 = 0.0
    @k0 = 0.0
    @k1 = 0.0
    self
  end

  def tracking?
    !@position.nil?
  end

  # One time step with a reading. Returns the filtered position.
  def update(z)
    z = z.to_f
    if @position.nil?
      # First reading: we know where, to within the sensor, and nothing
      # about how fast. 2r/dt^2 is the variance of the speed two readings
      # would give, which is all the next step can add.
      @position = z
      @velocity = 0.0
      @p00 = @r
      @p01 = 0.0
      @p11 = 2.0 * @r / (@dt * @dt)
      return z
    end
    advance
    p00 = @p00
    p01 = @p01
    y = z - @position
    s = p00 + @r
    k0 = p00 / s
    k1 = p01 / s
    @position += k0 * y
    @velocity += k1 * y
    @p00 = p00 - k0 * p00
    @p01 = p01 - k0 * p01
    @p11 -= k1 * p01
    @k0 = k0
    @k1 = k1
    @position
  end

  # One time step without a reading -- the sensor reported out of range, or
  # the frame was lost. The track coasts at its velocity and its
  # uncertainty grows. Returns the predicted position, or nil before the
  # first #update.
  def predict
    return nil if @position.nil?
    advance
    @position
  end

  # Standard deviation of the position / velocity estimate. Shrinks as
  # readings arrive, grows across #predict.
  def position_sd
    Math.sqrt(@p00)
  end

  def velocity_sd
    Math.sqrt(@p11)
  end

  # The gains the last #update used: position gain, and velocity gain
  # times dt. Once they stop changing they are the alpha and beta of an
  # AlphaBetaFilter that would track the same way.
  def alpha
    @k0
  end

  def beta
    @k1 * @dt
  end

  # Seconds until the track reaches target at the present velocity, or nil
  # if it is not heading there (or not tracking yet).
  #
  # A velocity the filter cannot tell from zero counts as not heading
  # anywhere: a target at rest still reads a fraction of a mm/s either way,
  # and dividing by that gives an arrival time of millions of seconds.
  # "Cannot tell" is one standard deviation, #velocity_sd.
  def time_to(target)
    pos = @position
    return nil if pos.nil?
    v = @velocity
    d = target - pos
    return 0.0 if d == 0
    return nil if v * v <= @p11 || (d > 0) != (v > 0)
    d / v
  end

  private

  # x = F x, P = F P F' + Q for F = [[1, dt], [0, 1]].
  def advance
    dt = @dt
    p01 = @p01
    p11 = @p11
    @position += @velocity * dt
    @p00 += dt * (2.0 * p01 + dt * p11) + @q00
    @p01 = p01 + dt * p11 + @q01
    @p11 = p11 + @q11
  end
end

# The fixed-gain tracker: predict with the velocity, then move the position
# alpha of the way to the reading and the velocity beta/dt of the way.
#
# Pick the gains by hand (alpha 0..1, beta 0..2; smaller is smoother and
# slower), or let .from_noise derive the pair a KalmanFilter with the same
# noise figures settles to.
class AlphaBetaFilter
  attr_reader :position, :velocity, :alpha, :beta, :dt

  def initialize(dt:, alpha:, beta:)
    raise ArgumentError, "dt must be positive" unless dt > 0
    raise ArgumentError, "alpha must be in 0..1" unless alpha > 0 && alpha <= 1
    raise ArgumentError, "beta must be in 0..2" unless beta > 0 && beta <= 2
    @dt = dt.to_f
    @alpha = alpha.to_f
    @beta = beta.to_f
    @beta_dt = @beta / @dt
    reset
  end

  # Steady-state gains for sensor noise measurement_sd and target
  # acceleration accel_sd (Kalata's tracking index). Same arguments as
  # KalmanFilter.new, same behaviour once that filter has converged.
  def self.from_noise(dt:, measurement_sd:, accel_sd:)
    lam = accel_sd.to_f * dt * dt / measurement_sd
    r = (4.0 + lam - Math.sqrt(8.0 * lam + lam * lam)) / 4.0
    a = 1.0 - r * r
    b = 2.0 * (2.0 - a) - 4.0 * Math.sqrt(1.0 - a)
    new(dt: dt, alpha: a, beta: b)
  end

  def reset
    @position = nil
    @velocity = 0.0
    self
  end

  def tracking?
    !@position.nil?
  end

  def update(z)
    z = z.to_f
    pos = @position
    if pos.nil?
      @position = z
      @velocity = 0.0
      return z
    end
    v = @velocity
    pos += v * @dt
    y = z - pos
    @velocity = v + @beta_dt * y
    @position = pos + @alpha * y
  end

  def predict
    pos = @position
    return nil if pos.nil?
    @position = pos + @velocity * @dt
  end
end
