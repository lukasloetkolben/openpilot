import numpy as np

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.lane_guard import CAR_HALF_WIDTH, CENTRE_HOLD, LANE_CHANGE_COOLDOWN, LINE_FADE_T, MARGIN, \
                                                       LOOKAHEAD_T, MAX_LAT_ACCEL, MAX_LAT_JERK, MIN_SPEED, ON_SPEED, ROOM_MIN, \
                                                       LaneGuard, get_centre_hold, get_shift
from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET
from openpilot.selfdrive.modeld.constants import ModelConstants

V_EGO = 20.0
SLOW = 12.0  # m/s, below MIN_SPEED, the guard is off
CURVE = 1 / 500.  # 1/m
LaneChangeState = log.LaneChangeState


def make_model(car_y=0.0, lane_width=3.0, left_prob=0.9, right_prob=0.9, lane_change=LaneChangeState.off, curve=CURVE, edge=1.0, edge_std=0.2):
  # lane centered on the car with curvature curve (1/m, positive right), planned path held at car_y (car center, m to the right),
  # road edges edge (m) outside the lane lines
  md = log.ModelDataV2.new_message()
  path_x = V_EGO * np.array(ModelConstants.T_IDXS)
  md.position.x = path_x.tolist()
  md.position.y = (car_y + CAMERA_OFFSET + curve / 2 * path_x ** 2).tolist()
  lane_lines = md.init('laneLines', 4)
  line_x = np.array(ModelConstants.X_IDXS)
  for i, y in enumerate((-1.5 * lane_width, -lane_width / 2, lane_width / 2, 1.5 * lane_width)):
    lane_lines[i].x = line_x.tolist()
    lane_lines[i].y = (y + curve / 2 * line_x ** 2).tolist()
  md.laneLineProbs = [0.5, left_prob, right_prob, 0.5]
  md.laneLineStds = [0.1] * 4
  road_edges = md.init('roadEdges', 2)
  for i, y in enumerate((-lane_width / 2 - edge, lane_width / 2 + edge)):
    road_edges[i].x = line_x.tolist()
    road_edges[i].y = (y + curve / 2 * line_x ** 2).tolist()
  md.roadEdgeStds = [edge_std] * 2
  md.meta.laneChangeState = lane_change
  return md


def settle(guard, md, active=True, steps=500, blinker=False, left_hand_traffic=False, v_ego=V_EGO):
  for _ in range(steps):
    curvature = guard.update(v_ego, md, active, blinker, left_hand_traffic)
  return curvature


class TestLaneGuard(OpenpilotTestCase):
  def test_centered_does_nothing(self):
    assert settle(LaneGuard(), make_model()) == 0.0

  def test_pushes_away_from_close_line(self):
    # left body edge 5 cm over the left line, positive curvature steers right
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6)) > 0.0
    assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6)) < 0.0

  def test_crossing_pushes_harder_than_close(self):
    close = settle(LaneGuard(), make_model(1.3 - CAR_HALF_WIDTH - 0.05, lane_width=2.6))
    over = settle(LaneGuard(), make_model(1.3 - CAR_HALF_WIDTH + 0.10, lane_width=2.6))
    assert 0.0 > close > over

  def test_left_line_unguarded_on_unmarked_road(self):
    # only the left line is seen, likely the imagined middle of the road
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.10)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, right_prob=0.3)) == 0.0

  def test_lone_curb_line_unguarded_with_road_beyond(self):
    # a bike lane or shoulder beyond the right line, the model moves into it to make room
    car_y = 1.3 - CAR_HALF_WIDTH + 0.10
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, left_prob=0.3, edge=2.0)) < 0.0
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, left_prob=0.3, edge=3.0)) == 0.0
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, edge=3.0)) < 0.0
    assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6, right_prob=0.3, edge=3.0), left_hand_traffic=True) == 0.0

  def test_off_in_town(self):
    # the model leaves the lane on purpose there, e.g. into a bike lane to make room for oncoming traffic:
    # no push below MIN_SPEED, not on straights, not in curves and not at a road edge
    car_y = 1.3 - CAR_HALF_WIDTH + 0.3
    for curve in (0.0, -CURVE):
      assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, curve=curve), v_ego=SLOW) == 0.0
      assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6, curve=curve), v_ego=SLOW) == 0.0
    over_edge = 1.3 + 0.1 - CAR_HALF_WIDTH + 0.05
    assert settle(LaneGuard(), make_model(over_edge, lane_width=2.6, edge=0.1), v_ego=SLOW) == 0.0
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, curve=-CURVE)) < 0.0

  def test_speed_hysteresis(self):
    # on above ON_SPEED, then off again only below MIN_SPEED: cruising at 50 km/h does not switch it
    guard = LaneGuard()
    md = make_model(1.3 - CAR_HALF_WIDTH + 0.3, lane_width=2.6)
    between = (MIN_SPEED + ON_SPEED) / 2
    assert settle(guard, md, v_ego=between) == 0.0
    assert settle(guard, md, v_ego=ON_SPEED + 0.5) < 0.0
    assert settle(guard, md, v_ego=between) < 0.0
    assert settle(guard, md, v_ego=MIN_SPEED - 0.5) == 0.0
    assert settle(guard, md, v_ego=between) == 0.0

  def test_fast_straights_push_only_when_crossing(self):
    # no margin on straights, the car barely fits in narrow lanes with it
    inside = 1.3 - CAR_HALF_WIDTH - 0.05
    assert settle(LaneGuard(), make_model(inside, lane_width=2.6, curve=0.0)) == 0.0
    assert settle(LaneGuard(), make_model(-inside, lane_width=2.6, curve=0.0)) == 0.0
    assert settle(LaneGuard(), make_model(inside, lane_width=2.6)) < 0.0
    over = 1.3 - CAR_HALF_WIDTH + 0.05
    assert settle(LaneGuard(), make_model(over, lane_width=2.6, curve=0.0)) < 0.0
    assert settle(LaneGuard(), make_model(-over, lane_width=2.6, curve=0.0)) > 0.0
    # the lone far line is still not guarded
    assert settle(LaneGuard(), make_model(-over, lane_width=2.6, curve=0.0, right_prob=0.3)) == 0.0

  def test_lines_unguarded_in_sharp_bend_lines_miss(self):
    # the plan follows a sharp right bend whose lines run too straight, it crosses the right line only on the model's map.
    # Road edges unsure, they are guarded regardless
    car_y = 1.3 - CAR_HALF_WIDTH - 0.10
    md = make_model(car_y, lane_width=2.6, curve=1 / 200., edge_std=1.5)
    path_x = np.array(md.position.x)
    md.position.y = (car_y + CAMERA_OFFSET + 1 / 70. / 2 * path_x ** 2).tolist()
    assert settle(LaneGuard(), md) == 0.0
    # a plan cutting a gentle curve, only somewhat tighter than the lines, stays guarded
    md.position.y = (car_y + CAMERA_OFFSET + 1 / 150. / 2 * path_x ** 2).tolist()
    assert settle(LaneGuard(), md) < 0.0

  def test_road_edge_always_guarded(self):
    # body 5 cm over the road edge, on a straight and without trusted lane lines
    car_y = 1.3 + 0.1 - CAR_HALF_WIDTH + 0.05
    for curve, prob in ((0.0, 0.9), (CURVE, 0.1)):
      assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, curve=curve, edge=0.1, left_prob=prob, right_prob=prob)) < 0.0
      assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6, curve=curve, edge=0.1, left_prob=prob, right_prob=prob)) > 0.0

  def test_road_edge_guarded_with_blinker_and_lane_change(self):
    car_y = 1.3 + 0.1 - CAR_HALF_WIDTH + 0.05
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, edge=0.1), blinker=True) < 0.0
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, edge=0.1, lane_change=LaneChangeState.laneChangeStarting)) < 0.0

  def test_road_edge_ignores_far_crossing(self):
    # a turn whose plan only crosses the edge 2 s ahead, where the edge often runs straight on past the junction
    md = make_model(lane_width=2.6, curve=0.0, edge=0.5, left_prob=0.3, right_prob=0.3)
    path_x = np.array(md.position.x)
    md.position.y = (np.array(md.position.y) + 0.0006 * path_x ** 2).tolist()
    assert settle(LaneGuard(), md) == 0.0

  def test_ignores_unsure_road_edge(self):
    car_y = 1.3 + 0.1 - CAR_HALF_WIDTH + 0.05
    for prob, pushed in ((0.3, False), (0.9, True)):  # without trusted lines nothing else pushes there
      md = make_model(car_y, lane_width=2.6, curve=0.0, edge=0.1, edge_std=1.5, left_prob=prob, right_prob=prob)
      assert (settle(LaneGuard(), md) < 0.0) == pushed

  def test_narrow_lane_centered(self):
    # both margins overlap, the pushes from both lines cancel when centered
    # up to interpolating the curved path and lines on their different grids
    assert abs(settle(LaneGuard(), make_model(lane_width=2.1))) < 0.02 / V_EGO ** 2
    assert settle(LaneGuard(), make_model(-0.05, lane_width=2.1)) > 0.0

  def test_ignores_unsure_line(self):
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, left_prob=0.3)) == 0.0

  def test_line_hysteresis(self):
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, left_prob=0.65)) == 0.0
    guard = LaneGuard()
    settle(guard, make_model(car_y, lane_width=2.6, left_prob=0.8))
    assert settle(guard, make_model(car_y, lane_width=2.6, left_prob=0.65)) > 0.0
    assert settle(guard, make_model(car_y, lane_width=2.6, left_prob=0.55)) == 0.0

  def test_ignores_too_narrow_lane(self):
    assert settle(LaneGuard(), make_model(-0.3, lane_width=1.9)) == 0.0

  def test_wide_lane_guards_right_line_only(self):
    # no center line, the left line is the far road edge
    assert settle(LaneGuard(), make_model(-(2.5 - CAR_HALF_WIDTH + 0.05), lane_width=5.0)) == 0.0
    assert settle(LaneGuard(), make_model(2.5 - CAR_HALF_WIDTH + 0.05, lane_width=5.0)) < 0.0

  def test_left_hand_traffic_mirrors_curb_line(self):
    # the curb line is on the left: a lone right line is the imagined middle of the road, a lone left line is guarded
    car_y = 1.3 - CAR_HALF_WIDTH + 0.10
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6, left_prob=0.3), left_hand_traffic=True) == 0.0
    assert settle(LaneGuard(), make_model(-car_y, lane_width=2.6, right_prob=0.3), left_hand_traffic=True) > 0.0
    # a wide lane guards only the left line
    assert settle(LaneGuard(), make_model(2.5 - CAR_HALF_WIDTH + 0.05, lane_width=5.0), left_hand_traffic=True) == 0.0
    assert settle(LaneGuard(), make_model(-(2.5 - CAR_HALF_WIDTH + 0.05), lane_width=5.0), left_hand_traffic=True) > 0.0
    # a normal lane still guards both lines
    assert settle(LaneGuard(), make_model(car_y, lane_width=2.6), left_hand_traffic=True) < 0.0

  def test_off_during_and_after_lane_change(self):
    guard = LaneGuard()
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(guard, make_model(car_y, lane_width=2.6, lane_change=LaneChangeState.laneChangeStarting)) == 0.0
    steps = int(LANE_CHANGE_COOLDOWN / guard.dt) - 1
    assert settle(guard, make_model(car_y, lane_width=2.6), steps=steps) == 0.0
    assert settle(guard, make_model(car_y, lane_width=2.6)) > 0.0

  def test_off_with_blinker_and_after(self):
    # the blinker alone pauses it, e.g. below the lane change speed where laneChangeState stays off
    guard = LaneGuard()
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    assert settle(guard, make_model(car_y, lane_width=2.6), blinker=True) == 0.0
    steps = int(LANE_CHANGE_COOLDOWN / guard.dt) - 1
    assert settle(guard, make_model(car_y, lane_width=2.6), steps=steps) == 0.0
    assert settle(guard, make_model(car_y, lane_width=2.6)) > 0.0

  def test_nan_does_not_stick(self):
    # a NaN anywhere in the model output must not get stuck in the guard's curvature
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    for name in ('line', 'path', 'edge'):
      bad = make_model(car_y, lane_width=2.6)
      if name == 'line':
        bad.laneLines[1].y = [float('nan')] * len(bad.laneLines[1].y)
      elif name == 'path':
        bad.position.y = [float('nan')] * len(bad.position.y)
      else:
        bad.roadEdges[0].y = [float('nan')] * len(bad.roadEdges[0].y)
      guard = LaneGuard()
      assert np.isfinite(settle(guard, bad, steps=5))
      assert settle(guard, make_model(car_y, lane_width=2.6)) > 0.0

  def test_limits(self):
    guard = LaneGuard()
    md = make_model(1.0, lane_width=2.6)
    first = guard.update(V_EGO, md, True)
    assert 0.0 > first >= -MAX_LAT_JERK / V_EGO ** 2 * guard.dt - 1e-12
    assert settle(guard, md) >= -MAX_LAT_ACCEL / V_EGO ** 2 - 1e-12

  def test_ramps_out_when_inactive(self):
    guard = LaneGuard()
    md = make_model(-1.0, lane_width=2.6)
    settle(guard, md)
    assert settle(guard, md, active=False) == 0.0

  def test_room_cap(self):
    # a push never takes the plan closer than ROOM_MIN to a line on the side it pushes to
    path_x = V_EGO * np.array(ModelConstants.T_IDXS)
    path_y = np.full(len(path_x), CAMERA_OFFSET)
    line_x = np.array(ModelConstants.X_IDXS)
    def line_at(y):
      return line_x, np.full(len(line_x), y)
    left = line_at(-CAR_HALF_WIDTH + 0.05)  # 5 cm over the left line
    def shift(room):
      return get_shift(path_x, path_y, left, None, None, None, None, line_at(CAR_HALF_WIDTH + room), None, (1.0, 0.0), MARGIN)[0]
    assert np.all(shift(1.0) > 0.0)
    assert np.allclose(shift(ROOM_MIN + 0.05), 0.05)
    assert np.all(shift(ROOM_MIN - 0.05) == 0.0)

  def test_never_past_centre(self):
    # far over the left line of a lane only a little wider than the car: the push aims at the centre, not beyond it
    path_x = V_EGO * np.array(ModelConstants.T_IDXS)
    car_y = -0.8
    path_y = np.full(len(path_x), car_y + CAMERA_OFFSET)
    line_x = np.array(ModelConstants.X_IDXS)
    left, right = (line_x, np.full(len(line_x), -1.1)), (line_x, np.full(len(line_x), 1.1))
    def centre(x):
      return np.zeros_like(x)
    shift = get_shift(path_x, path_y, left, right, None, None, left, right, centre, (1.0, 1.0), MARGIN)[0]
    assert np.all(shift > 0.0)
    assert np.all(car_y + shift <= 1e-9)

  def test_holds_centre_after_push(self):
    # after pushing away from the left line, a plan carrying the car past the centre is held back for CENTRE_HOLD
    guard = LaneGuard()
    settle(guard, make_model(-(1.3 - CAR_HALF_WIDTH + 0.05), lane_width=2.6))
    past = make_model(0.3, lane_width=3.6)
    assert settle(guard, past, steps=int(1.0 / guard.dt)) < 0.0
    assert settle(guard, past, steps=int(2 * CENTRE_HOLD / guard.dt)) == 0.0  # hold over, released with the jerk limit
    # without a push before, the same plan is left alone
    assert settle(LaneGuard(), past) == 0.0
    # and it never takes the car back closer than MARGIN to the line it was pushed away from
    path_x = V_EGO * np.array(ModelConstants.T_IDXS)
    car, shift = np.full(len(LOOKAHEAD_T), 0.3), np.zeros(len(LOOKAHEAD_T))
    line_x = np.array(ModelConstants.X_IDXS)
    left = (line_x, np.full(len(line_x), 0.3 - CAR_HALF_WIDTH - MARGIN - 0.1))
    hold = get_centre_hold(path_x, car, shift, np.zeros(len(LOOKAHEAD_T)), left, None, 1.0)
    assert np.allclose(hold, -0.1)

  def test_smooth_onset(self):
    # the plan drifting slowly toward the left line: the push starts from zero and grows steadily, no on-off
    guard = LaneGuard()
    curvatures = []
    for car_y in np.linspace(-0.1, -(1.3 - CAR_HALF_WIDTH + 0.1), 600):
      curvatures.append(guard.update(V_EGO, make_model(car_y, lane_width=2.6), True))
    accel = np.array(curvatures) * V_EGO ** 2
    assert accel[0] == 0.0 and accel[-1] > 0.1
    assert np.all(np.diff(accel) >= -1e-9)
    assert np.max(np.diff(accel)) < 0.5 * MAX_LAT_JERK * guard.dt

  def test_line_fades_in(self):
    # a line that just became trusted is guarded fully only after LINE_FADE_T
    car_y = -(1.3 - CAR_HALF_WIDTH + 0.05)
    full = settle(LaneGuard(), make_model(car_y, lane_width=2.6))
    guard = LaneGuard()
    settle(guard, make_model(car_y, lane_width=2.6, left_prob=0.3))
    guard.filtered = guard.accel = 0.0
    early = settle(guard, make_model(car_y, lane_width=2.6), steps=int(0.5 * LINE_FADE_T / guard.dt))
    assert 0.0 < early < full
