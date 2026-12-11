import math
from model import Driver
from telemetry import Telemetry

TRACK_WIDTH_M = 0.550   # Full track width in meters
HALF_TRACK_M = TRACK_WIDTH_M * 0.5   # 0.275 m (jumatate din latimea pistei)
MIN_TURN_RADIUS_M = 0.47    # SteeringAckerman min_radius
MAX_CURVATURE = 1.0 / MIN_TURN_RADIUS_M
BASE_SPEED_MPS = 1.0    # max = 5.0 in Traction

CONSOLE_OUTPUT = {
    "show_error": True,           # Eroarea fata de centru (m si %)
    "show_kinematics": False,     # Viteza si unghiul/curbura de viraj
    "show_center_status": True,   # Cat timp a stat pe linia de centru
    "show_curve_events": True,    # Alerta la fiecare curba
    "show_intersections": True,   # Alerta la fiecare intersectie
    "show_lap_times": True,       # Timpul la finalul fiecarui lap
    "print_every_n_frames": 20    # Cat de des afiseaza starea (20 cadre = de 3 ori pe secunda)
}


class TeamDriver(Driver):
    def __init__(self, start_info):
        super().__init__(start_info)
        self.speed = 0.0    # m/s
        self.steer = 0.0    # curvature 1/r (0 = straight, + = left, - = right)

        # Dynamic lookahead bounds
        self.lookahead_min_m = 0.15
        self.lookahead_max_m = 0.52
        self.lookahead_floor_m = 0.27
        self.lookahead_clamp_max_m = 0.55
        self.lookahead_speed_gain = 0.18
        self.outer_wall_offset_scale = 0.85

        # Speed (constant while tuning)
        self.speed_const = 0.6
        self.v_max = 0.8
        self.v_min = 0.35
        self.speed_curve_exp = 1.5
        self.curve_shrink = 0.3    # Temporary

        # Pure Pursuit + filtered derivative damping
        self.k_pp = 1.05    # Pure pursuit gain
        self.kd = 0.08  # Derivative gain (amortizeaza oscilatiile)
        self.d_alpha = 0.45
        self.max_tangent_adv_m = 0.08

        # Lost-line handling
        self.lost_frames = 0
        self.hold_frames = 10

        # Intersection state (foloseste intersection_info validat geometric)
        self.in_intersection = False
        self.inter_confirm = 0
        self.inter_y_near = None
        self.inter_y_far = None
        self.inter_cooldown_m = 0.0

        # Controller state
        self.prev_target_x = None
        self.d_error_filt = 0.0

        # Telemetrie
        self.telemetry = Telemetry(
            track_width_m=TRACK_WIDTH_M,
            console_config=CONSOLE_OUTPUT
        )

    def _compute_lookahead_y(self, actual_speed_mps):
        """Continuous lookahead distance L_d in [0.30, 0.58] m."""
        ld = self.lookahead_min_m + self.lookahead_speed_gain * actual_speed_mps
        steer_ratio = min(abs(self.steer) / MAX_CURVATURE, 1.0)
        ld *= (1.0 - self.curve_shrink * steer_ratio)
        return max(self.lookahead_floor_m, min(ld, self.lookahead_clamp_max_m))

    # Functie izolata de target speed pentru Andrei sa implementeze speed scheduler
    def _compute_target_speed(self, steer_curvature, target_x, target_y):
        """Isolated speed boundry for longitudinal profile integration"""
        steer_ratio = min(abs(steer_curvature) / MAX_CURVATURE, 1.0)
        return self.v_max - (self.v_max - self.v_min) * (steer_ratio ** self.speed_curve_exp)

    def _extract_segments(self, car, lines_info):
        """Converteste segmentele Pixy2 in coordonate orto (m), limitat la 16 segmente."""
        MAX_SEGMENTS = 16
        MIN_SEG_LEN_M = 0.06
        MIN_Y_M = 0.12
        MAX_EXTRACT_Y_M = 1.25

        segments = []
        if not lines_info or car.calibration_pattern.M is None:
            return segments

        for line in lines_info[:MAX_SEGMENTS]:
            p0 = car.calibration_pattern.cam_coord_to_orto_m(line[1], line[2])
            p1 = car.calibration_pattern.cam_coord_to_orto_m(line[3], line[4])
            x0, y0 = p0[0], p0[1]
            x1, y1 = p1[0], p1[1]

            # Orientam segmentul dinspre masina spre inainte (y0 <= y1)
            if y0 > y1:
                x0, x1 = x1, x0
                y0, y1 = y1, y0

            dx = x1 - x0
            dy = y1 - y0
            seg_len = math.sqrt(dx * dx + dy * dy)
            if seg_len < MIN_SEG_LEN_M or y1 < MIN_Y_M or y0 > MAX_EXTRACT_Y_M:
                continue

            tx = dx / seg_len
            ty = dy / seg_len
            segments.append({
                "x0": x0, "y0": y0, "x1": x1, "y1": y1,
                "dx": dx, "dy": dy, "len": seg_len,
                "x_mid": 0.5 * (x0 + x1), "y_mid": 0.5 * (y0 + y1),
                "abs_angle": abs(math.atan2(dx, dy)),
                "tx": tx, "ty": ty, "nx": ty, "ny": -tx,
            })
        return segments

    def _has_center_blocker(self, segments, y_lo, y_hi):
        """Returneaza True daca un perete inchide coridorul central (curba stransa, nu intersectie)."""
        for s in segments:
            if s["y1"] < y_lo or s["y0"] > y_hi:
                continue
            x_min = min(s["x0"], s["x1"])
            x_max = max(s["x0"], s["x1"])
            if x_min < -0.05 and x_max > 0.05:
                return True
            if s["abs_angle"] > 0.75 and s["len"] >= 0.15:
                if abs(s["x0"]) < 0.12 or abs(s["x1"]) < 0.12 or abs(s["x_mid"]) < 0.12:
                    return True
        return False

    def _detect_intersection(self, car, segments, intersection_info):
        """
        Detecteaza intersectiile combinand intersection_info de la Pixy2
        cu validarea geometrica a ramurilor si peretilor longitudinali.
        Returneaza (detected, y_near, y_far).
        """
        if car.calibration_pattern.M is None:
            return False, None, None

        INTE_MIN_X_M = 0.14          # Exclude barele liniei de start (|x| <= 0.13 m)
        INTE_MAX_X_M = 0.48          # Exclude buclele vecine ale pistei
        INTE_MIN_Y_M = 0.15
        INTE_MAX_Y_M = 1.05
        WING_MIN_ANGLE_RAD = 1.00    # ~57 deg
        WING_MIN_LEN_M = 0.08
        WING_OUTER_MIN_X = 0.35
        STRAIGHT_MAX_ANGLE_RAD = 0.38
        GAP_MIN_M = 0.40
        GAP_MAX_M = 0.70

        # 1. Filtram punctele raportate de Pixy2 in corridorul benzii curente
        valid_intes = []
        if intersection_info:
            for inte in intersection_info:
                if len(inte) < 3:
                    continue
                ix, iy = car.calibration_pattern.cam_coord_to_orto_m(inte[1], inte[2])
                if INTE_MIN_X_M <= abs(ix) <= INTE_MAX_X_M and INTE_MIN_Y_M <= iy <= INTE_MAX_Y_M:
                    valid_intes.append((ix, iy, inte[0]))

        # 2. Clasificam aripile laterale (spre exterior) si peretii longitudinali drepti
        left_wings = []
        right_wings = []
        straight_left = []
        straight_right = []

        for s in segments:
            x0, x1 = s["x0"], s["x1"]
            if s["abs_angle"] >= WING_MIN_ANGLE_RAD and s["len"] >= WING_MIN_LEN_M and s["y_mid"] <= INTE_MAX_Y_M:
                x_in_l, x_out_l = max(x0, x1), min(x0, x1)
                if -0.50 <= x_in_l <= -0.12 and x_out_l <= -WING_OUTER_MIN_X and (x_in_l - x_out_l) >= 0.09:
                    left_wings.append((s["y_mid"], x_in_l, x_out_l))
                    continue

                x_in_r, x_out_r = min(x0, x1), max(x0, x1)
                if 0.12 <= x_in_r <= 0.50 and x_out_r >= WING_OUTER_MIN_X and (x_out_r - x_in_r) >= 0.09:
                    right_wings.append((s["y_mid"], x_in_r, x_out_r))
                    continue

            if s["abs_angle"] <= STRAIGHT_MAX_ANGLE_RAD and abs(x0) <= 0.48:
                if x0 < 0.0:
                    straight_left.append(s)
                else:
                    straight_right.append(s)

        all_straight = straight_left + straight_right
        all_wings = left_wings + right_wings

        def infer_bounds(y_level):
            cand_near = (y_level, y_level + TRACK_WIDTH_M)
            cand_far = (max(0.0, y_level - TRACK_WIDTH_M), y_level)
            if self.in_intersection and self.inter_y_far is not None:
                if abs(cand_far[1] - self.inter_y_far) < abs(cand_near[1] - self.inter_y_far):
                    return cand_far
                return cand_near
            has_entry = any(s["y0"] < y_level - 0.05 and y_level - 0.14 <= s["y1"] <= y_level + 0.12 for s in all_straight)
            has_exit = any(y_level - 0.12 <= s["y0"] <= y_level + 0.14 and s["y1"] > y_level + 0.05 for s in all_straight)
            if has_exit and not has_entry and y_level < 0.75:
                return cand_far
            return cand_near

        # Cazul A: 2+ puncte intersection_info valide care formeaza colturile intersectiei
        for i in range(len(valid_intes)):
            ix1, iy1, _ = valid_intes[i]
            for j in range(i + 1, len(valid_intes)):
                ix2, iy2, _ = valid_intes[j]
                dy_i = abs(iy1 - iy2)
                opposite_sides = (ix1 * ix2) < 0.0 and 0.35 <= abs(ix1 - ix2) <= 0.78
                same_side = (ix1 * ix2) > 0.0 and abs(ix1 - ix2) <= 0.18
                if opposite_sides and dy_i <= 0.24:
                    y_near, y_far = infer_bounds(0.5 * (iy1 + iy2))
                    if not self._has_center_blocker(segments, y_near - 0.05, y_far + 0.05):
                        return True, y_near, y_far
                if (opposite_sides or same_side) and GAP_MIN_M <= dy_i <= GAP_MAX_M:
                    y_near, y_far = min(iy1, iy2), max(iy1, iy2)
                    if not self._has_center_blocker(segments, y_near - 0.05, y_far + 0.05):
                        return True, y_near, y_far

        # Cazul B: 1 punct intersection_info valid + confirmare geometrica (aripa + continuare dreapta)
        if valid_intes and abs(self.steer) < 0.55 * MAX_CURVATURE:
            for ix, iy, _ in valid_intes:
                has_wing_near = any(
                    (ix * x_in > 0.0) and math.hypot(ix - x_in, iy - yw) <= 0.24
                    for yw, x_in, _ in all_wings
                )
                if not has_wing_near:
                    continue
                y_near, y_far = infer_bounds(iy)
                has_far_straight = any(
                    s["y0"] >= y_near + 0.32 and s["y0"] <= y_far + 0.20
                    for s in all_straight
                )
                has_opp_wing = any(
                    (ix * x_in < 0.0) and (abs(yw - y_near) <= 0.22 or abs(yw - y_far) <= 0.22)
                    for yw, x_in, _ in all_wings
                )
                if (has_far_straight or has_opp_wing) and not self._has_center_blocker(segments, y_near - 0.05, y_far + 0.05):
                    return True, y_near, y_far

        # Cazul C (fallback cand Pixy2 rateaza intersection_info): aripi bilaterale opuse
        for yl, xin_l, xout_l in left_wings:
            for yr, xin_r, xout_r in right_wings:
                if not (0.36 <= (xin_r - xin_l) <= 0.75 and (xout_r - xout_l) >= 0.84):
                    continue
                dy_lr = abs(yl - yr)
                if dy_lr <= 0.22:
                    y_near, y_far = infer_bounds(0.5 * (yl + yr))
                    if not self._has_center_blocker(segments, y_near - 0.05, y_far + 0.05):
                        return True, y_near, y_far
                elif GAP_MIN_M <= dy_lr <= GAP_MAX_M:
                    y_near, y_far = min(yl, yr), max(yl, yr)
                    if not self._has_center_blocker(segments, y_near - 0.05, y_far + 0.05):
                        return True, y_near, y_far

        # Cazul C2 (fallback): gol coliniar de ~0.55 m simultan pe ambele margini drepte
        def find_gaps(side_segs):
            gaps = []
            for s_near in side_segs:
                for s_far in side_segs:
                    gap = s_far["y0"] - s_near["y1"]
                    if GAP_MIN_M <= gap <= GAP_MAX_M:
                        x_pred = s_near["x1"] + (s_near["tx"] / max(s_near["ty"], 0.5)) * gap
                        if abs(x_pred - s_far["x0"]) <= 0.14:
                            gaps.append((s_near["y1"], s_far["y0"]))
            return gaps

        for ynl, yfl in find_gaps(straight_left):
            for ynr, yfr in find_gaps(straight_right):
                if abs(ynl - ynr) <= 0.22:
                    y_near, y_far = 0.5 * (ynl + ynr), 0.5 * (yfl + yfr)
                    if not self._has_center_blocker(segments, y_near - 0.05, y_far + 0.05):
                        return True, y_near, y_far

        return False, None, None

    def _reset_intersection(self, cooldown_m=0.0):
        self.in_intersection = False
        self.inter_confirm = 0
        self.inter_y_near = None
        self.inter_y_far = None
        if cooldown_m > 0.0:
            self.inter_cooldown_m = cooldown_m

    def _update_intersection_state(self, segments, detected, y_near, y_far, lookahead_y, actual_speed_mps, dt):
        step_m = max(actual_speed_mps, 0.20) * dt

        if self.inter_cooldown_m > 0.0:
            self.inter_cooldown_m = max(0.0, self.inter_cooldown_m - step_m)

        if self.in_intersection:
            self.inter_y_far -= step_m
            if self.inter_y_near is not None:
                self.inter_y_near = max(0.0, self.inter_y_near - step_m)

            # Siguranta: iesire imediata daca apare un perete care inchide centrul in fata
            if self._has_center_blocker(segments, max(0.15, self.inter_y_near or 0.15), self.inter_y_far + 0.05):
                self._reset_intersection(cooldown_m=0.0)
                return

        if detected and y_near is not None and y_far is not None:
            if self.in_intersection:
                if abs(y_far - self.inter_y_far) <= 0.25:
                    self.inter_y_near = y_near
                    self.inter_y_far = y_far
            elif self.inter_cooldown_m <= 0.0 and y_near <= lookahead_y + 0.25:
                self.inter_confirm += 1
                if self.inter_confirm >= 2:
                    self.in_intersection = True
                    self.inter_y_near = y_near
                    self.inter_y_far = y_far
        else:
            self.inter_confirm = 0

        if self.in_intersection and (self.inter_y_far is None or self.inter_y_far <= 0.22):
            self._reset_intersection(cooldown_m=0.35)

    def _compute_target_x(self, segments, lookahead_y):
        """
        Calculeaza pozitia laterala tinta target_x (m) fata de puntea spate
        (negativ = stanga, pozitiv = dreapta), selectand cea mai buna margine
        stanga si/sau dreapta la distanta de lookahead.
        """
        if not segments:
            return None, None

        MAX_START_Y_M = 1.10                 # Ignora segmente care incep prea departe
        MAX_BASE_X_M = 0.75                  # Respinge alte portiuni de pista din lateral
        HORIZ_ANGLE_RAD = 1.22               # ~70 deg fata de directia de mers (+Y)
        INTER_MAX_WALL_ANGLE_RAD = 0.60      # ~34 deg: in intersectie ignora colturile/ramurile
        START_BAR_MAX_LEN_M = 0.18           # Lungime maxima pt. marcajele de start
        START_BAR_MAX_X_M = 0.26             # Pozitie laterala maxima pt. linia de start
        MIN_LANE_WIDTH_M = 0.30              # Latime minima valida intre doua margini
        MAX_LANE_WIDTH_M = 0.85              # Latime maxima valida intre doua margini
        MAX_Y_DIFF_M = 0.14                  # Diferenta maxima de distanta intre stanga si dreapta
        MIN_PAIR_Y_M = 0.24                  # Floor for two-wall pairing before inner wall exits FOV
        MIN_LONGITUDINAL_TY = 0.35           # Guard against dividing by near-zero ty

        # In intersectie, daca lookahead_y cade in golul de 55 cm si vedem iesirea, vizam iesirea
        eff_lookahead = lookahead_y
        if (
            self.in_intersection
            and self.inter_y_near is not None
            and self.inter_y_far is not None
            and self.inter_y_near < lookahead_y < self.inter_y_far
        ):
            has_exit_wall = any(
                s["y0"] >= self.inter_y_far - 0.10
                and s["y0"] <= MAX_START_Y_M
                and s["abs_angle"] <= INTER_MAX_WALL_ANGLE_RAD
                and abs(s["x0"]) <= MAX_BASE_X_M
                for s in segments
            )
            if has_exit_wall:
                eff_lookahead = min(self.inter_y_far + 0.06, 0.72)

        # Pasul 1: numaram segmentele longitudinale (identic cu originalul in afara intersectiei)
        longitudinal_count = 0
        for s in segments:
            if s["y0"] > MAX_START_Y_M:
                continue
            if s["abs_angle"] <= HORIZ_ANGLE_RAD:
                longitudinal_count += 1

        # Pasul 2: selectam cea mai buna margine stanga si cea mai buna margine dreapta
        has_left = False
        best_left_cost = 1e9
        left_x = left_y = left_nx = left_ny = left_tx = left_ty = 0.0

        has_right = False
        best_right_cost = 1e9
        right_x = right_y = right_nx = right_ny = right_tx = right_ty = 0.0

        for s in segments:
            x0, y0, x1, y1 = s["x0"], s["y0"], s["x1"], s["y1"]
            if y0 > MAX_START_Y_M:
                continue

            dx, dy, seg_len = s["dx"], s["dy"], s["len"]
            x_mid, abs_angle = s["x_mid"], s["abs_angle"]

            # Ignoram liniutele orizontale ale liniei de start din interiorul pistei
            if (
                abs_angle > HORIZ_ANGLE_RAD
                and seg_len < START_BAR_MAX_LEN_M
                and abs(x_mid) < START_BAR_MAX_X_M
            ):
                continue

            # In intersectie: ignoram ramurile perpendiculare si colturile inclinate
            if self.in_intersection:
                if abs_angle > INTER_MAX_WALL_ANGLE_RAD:
                    continue
            else:
                # In afara intersectiei: comportament identic cu codul initial
                if abs_angle > HORIZ_ANGLE_RAD and longitudinal_count > 0:
                    continue

            # Ignoram segmentele care pornesc prea departe lateral (alte bucle ale pistei)
            if abs(x0) > MAX_BASE_X_M:
                continue

            # Evaluam segmentul in punctul cel mai apropiat de eff_lookahead
            if eff_lookahead <= y0:
                t = 0.0
            elif eff_lookahead >= y1:
                t = 1.0
            elif dy > 1e-6:
                t = (eff_lookahead - y0) / dy
            else:
                t = 0.5

            x_eval = x0 + t * dx
            y_eval = y0 + t * dy

            if abs_angle > HORIZ_ANGLE_RAD:
                is_left = dx > 0.0
            else:
                is_left = x0 < 0.0

            len_bonus = seg_len if seg_len < 0.5 else 0.5
            if is_left:
                cost = 2.0 * abs(y_eval - eff_lookahead) + abs(x0 + HALF_TRACK_M) - 0.3 * len_bonus
                if cost < best_left_cost:
                    best_left_cost = cost
                    has_left = True
                    left_x, left_y = x_eval, y_eval
                    left_nx, left_ny = s["nx"], s["ny"]
                    left_tx, left_ty = s["tx"], s["ty"]
            else:
                cost = 2.0 * abs(y_eval - eff_lookahead) + abs(x0 - HALF_TRACK_M) - 0.3 * len_bonus
                if cost < best_right_cost:
                    best_right_cost = cost
                    has_right = True
                    right_x, right_y = x_eval, y_eval
                    right_nx, right_ny = s["nx"], s["ny"]
                    right_tx, right_ty = s["tx"], s["ty"]

        # Pasul 3: calculam centrul benzii din cele 2 margini sau din singura margine valida
        if has_left and has_right:
            lane_width = right_x - left_x
            y_pair = min(left_y, right_y)
            if (
                MIN_LANE_WIDTH_M <= lane_width <= MAX_LANE_WIDTH_M
                and abs(left_y - right_y) <= MAX_Y_DIFF_M
                and y_pair >= MIN_PAIR_Y_M
                and abs(left_ty) > MIN_LONGITUDINAL_TY
                and abs(right_ty) > MIN_LONGITUDINAL_TY
            ):
                lx_pair = left_x + (left_tx / left_ty) * (y_pair - left_y)
                rx_pair = right_x + (right_tx / right_ty) * (y_pair - right_y)
                return 0.5 * (lx_pair + rx_pair), y_pair

            # Drop the border closer to exiting FOV or higher in cost (un singur bloc, fara dubla eliminare)
            if left_y < MIN_PAIR_Y_M:
                has_left = False
            elif right_y < MIN_PAIR_Y_M:
                has_right = False
            elif best_left_cost <= best_right_cost:
                has_right = False
            else:
                has_left = False

        if has_left:
            offset = HALF_TRACK_M
            if self.steer < -0.5 * MAX_CURVATURE:
                offset *= self.outer_wall_offset_scale
            cx = left_x + left_nx * offset
            cy = left_y + left_ny * offset
            adv = max(0.0, min(eff_lookahead - cy, self.max_tangent_adv_m))
            return cx + left_tx * adv, cy + left_ty * adv

        if has_right:
            offset = HALF_TRACK_M
            if self.steer > 0.5 * MAX_CURVATURE:
                offset *= self.outer_wall_offset_scale
            cx = right_x - right_nx * offset
            cy = right_y - right_ny * offset
            adv = max(0.0, min(eff_lookahead - cy, self.max_tangent_adv_m))
            return cx + right_tx * adv, cy + right_ty * adv

        return None, None

    def observe(self, car, pixy2_info=None):
        """Called every camera frame (~60Hz) by carsim.py"""
        if pixy2_info is None:
            return

        dt = 1.0 / 60.0  # Assuming 60Hz camera frame rate

        vector_info, lines_info, intersection_info = pixy2_info

        lookahead_y = self._compute_lookahead_y(car.motor.state)
        segments = self._extract_segments(car, lines_info)

        inter_detected, y_near, y_far = self._detect_intersection(car, segments, intersection_info)
        self._update_intersection_state(segments, inter_detected, y_near, y_far, lookahead_y, car.motor.state, dt)

        # Target point on the lane center (rear-axle frame: +X right, +Y forward)
        target_x, target_y = self._compute_target_x(segments, lookahead_y)

        if target_x is not None and target_y is not None:
            self.lost_frames = 0

            ld_sq = max(0.06, target_x * target_x + target_y * target_y)
            kappa_pp = self.k_pp * (2.0 * target_x) / ld_sq

            # Derivative damping (inactive while kd = 0.0)
            if self.prev_target_x is None:
                d_raw = 0.0
            else:
                d_raw = (target_x - self.prev_target_x) / dt
            self.d_error_filt = self.d_alpha * d_raw + (1.0 - self.d_alpha) * self.d_error_filt
            d_clamped = max(-1.5, min(self.d_error_filt, 1.5))
            sat_fade = max(0.0, 1.0 - abs(self.steer) / MAX_CURVATURE)
            kappa_d = self.kd * d_clamped * sat_fade

            # Target on the right = negative curvature ; clamp to chassis limit
            raw_curvature = -(kappa_pp + kappa_d)
            if (
                self.in_intersection
                and self.inter_y_near is not None
                and self.inter_y_far is not None
                and self.inter_y_near <= 0.30
                and self.inter_y_far >= 0.25
            ):
                raw_curvature = max(-0.90, min(raw_curvature, 0.90))

            self.steer = max(-MAX_CURVATURE, min(raw_curvature, MAX_CURVATURE))
            self.speed = self._compute_target_speed(self.steer, target_x, target_y)

            self.prev_target_x = target_x

            if abs(self.steer) > 0.8 * MAX_CURVATURE:
                print(f"t={car.t:6.2f}  tx={target_x:+.3f} ty={target_y:.3f}  "
                      f"Ld={lookahead_y:.2f}  steer={self.steer:+.2f}  v={car.motor.state:.2f} ")
                print(f"steer_cmd={self.steer:+.2f} steer_act={car.steering.curvature_state:+.2f} tx={target_x:+.3f} ty={target_y:.3f}")
        else:
            # Line lost: in intersectie indreptam usor; altfel comportament identic cu originalul
            self.lost_frames += 1
            self.prev_target_x = None
            self.d_error_filt = 0.0
            if self.in_intersection:
                self.steer *= 0.75
                self.speed = max(self.v_min, 0.50)
            else:
                if self.lost_frames > self.hold_frames:
                    self.steer *= 0.85
                self.speed = 0.25

        # Actualizeaza telemetria cu intersectiile filtrate/confirmate
        self.telemetry.update(
            error=target_x,
            steer=self.steer,
            speed=self.speed,
            intersection_info=[1] if self.in_intersection else [],
            car=car,
            lines_info=lines_info
        )

    def control(self, car):
        """Called every physics step (1000 Hz) by VirtualCar.step()."""
        car.set_course_reference(self.speed, self.steer)
        return True