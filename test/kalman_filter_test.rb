class KalmanFilterTest < Picotest::Test
  DT = 0.005          # a 200 Hz sensor
  SD = 3.0            # mm
  ACCEL = 2000.0      # mm/s^2

  def test_first_update_returns_the_reading
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    assert_equal false, kf.tracking?
    assert_nil kf.position
    assert_nil kf.predict
    assert_in_delta 431.0, kf.update(431), 1e-9
    assert_equal true, kf.tracking?
    assert_in_delta 0.0, kf.velocity, 1e-9
    assert_in_delta SD, kf.position_sd, 1e-9
  end

  def test_constant_target
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    400.times { kf.update(250.0) }
    assert_in_delta 250.0, kf.position, 1e-6
    assert_in_delta 0.0, kf.velocity, 1e-6
  end

  def test_ramp_gives_velocity_without_lag
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    400.times { |i| kf.update(100.0 + 500.0 * DT * i) }
    assert_in_delta 500.0, kf.velocity, 0.5
    assert_in_delta 100.0 + 500.0 * DT * 399, kf.position, 0.05
  end

  # The point of the filter: speed from noisy positions. Differencing two
  # readings 3 mm wrong each is ~850 mm/s wrong; the filter has to do an
  # order of magnitude better on the same data.
  def test_velocity_beats_differencing_on_noisy_data
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    noise = Noise.new(42)
    raw_sq = 0.0
    kf_sq = 0.0
    n = 0
    last = nil
    1000.times do |i|
      z = 100.0 + 500.0 * DT * i + noise.gauss * SD
      kf.update(z)
      if i >= 200
        raw = (z - last) / DT
        raw_sq += (raw - 500.0) * (raw - 500.0)
        kf_sq += (kf.velocity - 500.0) * (kf.velocity - 500.0)
        n += 1
      end
      last = z
    end
    raw_rms = Math.sqrt(raw_sq / n)
    kf_rms = Math.sqrt(kf_sq / n)
    assert raw_rms > 600.0
    assert kf_rms < raw_rms / 10.0
    assert kf.velocity_sd < 100.0
  end

  def test_predict_coasts_and_grows_uncertain
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    400.times { |i| kf.update(100.0 + 500.0 * DT * i) }
    pos = kf.position
    sd = kf.position_sd
    10.times { kf.predict }
    assert_in_delta pos + 500.0 * DT * 10, kf.position, 0.1
    assert kf.position_sd > sd
    # and comes back when readings do
    kf.update(100.0 + 500.0 * DT * 410)
    assert kf.position_sd < SD
  end

  def test_time_to
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    assert_nil kf.time_to(0)
    # closing on the sensor at 500 mm/s from 2 m
    400.times { |i| kf.update(2000.0 - 500.0 * DT * i) }
    assert_in_delta kf.position / 500.0, kf.time_to(0), 0.01
    assert_nil kf.time_to(5000)
    assert_in_delta 0.0, kf.time_to(kf.position), 1e-12
  end

  # Seen on a real TSD20: a book standing still gave "arrives in
  # 56455347800809 s". At rest the answer is nil, whichever way the last
  # millimetre of noise happened to lean.
  def test_time_to_is_nil_at_rest
    kf = KalmanFilter.new(dt: DT, measurement_sd: 1.0, accel_sd: 3000.0)
    readings = [396, 397, 397, 396, 397, 397, 397, 395, 396, 397]
    400.times do |i|
      kf.update(readings[i % readings.size])
      assert_nil kf.time_to(0)
      assert_nil kf.time_to(1000)
    end
  end

  def test_reset
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    kf.update(1.0)
    kf.reset
    assert_equal false, kf.tracking?
    assert_in_delta 9.0, kf.update(9.0), 1e-9
  end

  def test_rejects_bad_arguments
    assert_raise(ArgumentError) { KalmanFilter.new(dt: 0, measurement_sd: 1, accel_sd: 1) }
    assert_raise(ArgumentError) { KalmanFilter.new(dt: 1, measurement_sd: 0, accel_sd: 1) }
    assert_raise(ArgumentError) { KalmanFilter.new(dt: 1, measurement_sd: 1, accel_sd: -1) }
  end

  # Deterministic gaussian-ish noise: twelve uniforms summed, unit variance.
  class Noise
    def initialize(seed)
      @s = seed
    end

    def gauss
      sum = 0.0
      12.times do
        @s = (1_103_515_245 * @s + 12_345) % 2_147_483_648
        sum += @s.to_f / 2_147_483_648
      end
      sum - 6.0
    end
  end
end

class AlphaBetaFilterTest < Picotest::Test
  DT = 0.005
  SD = 3.0
  ACCEL = 2000.0

  def test_ramp
    f = AlphaBetaFilter.new(dt: DT, alpha: 0.2, beta: 0.02)
    assert_nil f.predict
    2000.times { |i| f.update(100.0 + 500.0 * DT * i) }
    assert_in_delta 500.0, f.velocity, 0.5
    assert_in_delta 100.0 + 500.0 * DT * 1999, f.position, 0.05
    pos = f.position
    f.predict
    assert_in_delta pos + 500.0 * DT, f.position, 0.01
  end

  # .from_noise must hand back the gains the Kalman filter converges to.
  def test_from_noise_matches_converged_kalman
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    2000.times { kf.update(0.0) }
    ab = AlphaBetaFilter.from_noise(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    assert_in_delta kf.alpha, ab.alpha, 1e-6
    assert_in_delta kf.beta, ab.beta, 1e-6
  end

  def test_from_noise_tracks_like_kalman
    kf = KalmanFilter.new(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    ab = AlphaBetaFilter.from_noise(dt: DT, measurement_sd: SD, accel_sd: ACCEL)
    2000.times do |i|
      z = 100.0 + 300.0 * Math.sin(i * DT * 3.0)
      kf.update(z)
      ab.update(z)
    end
    assert_in_delta kf.position, ab.position, 0.01
    assert_in_delta kf.velocity, ab.velocity, 0.5
  end

  def test_rejects_bad_gains
    assert_raise(ArgumentError) { AlphaBetaFilter.new(dt: DT, alpha: 0, beta: 0.1) }
    assert_raise(ArgumentError) { AlphaBetaFilter.new(dt: DT, alpha: 1.5, beta: 0.1) }
    assert_raise(ArgumentError) { AlphaBetaFilter.new(dt: DT, alpha: 0.5, beta: 3) }
  end
end
