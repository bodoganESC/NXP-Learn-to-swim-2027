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

    def _compute_target_x(self, car, lines_info, lookahead_y):
        """
        Calculeaza pozitia laterala tinta target_x (m) fata de puntea spate
        (negativ = stanga, pozitiv = dreapta), selectand cea mai buna margine
        stanga si/sau dreapta la distanta de lookahead.
        """
        if not lines_info or car.calibration_pattern.M is None:
            return None, None

        MAX_SEGMENTS = 16                    # Limita fixa de segmente (portare in C)
        MIN_SEG_LEN_M = 0.06                 # Ignora segmentele scurte de zgomot
        MIN_Y_M = 0.12                       # Ignora segmente prea aproape de masina
        MAX_START_Y_M = 1.10                 # Ignora segmente care incep prea departe
        MAX_BASE_X_M = 0.75                  # Respinge alte portiuni de pista din lateral
        HORIZ_ANGLE_RAD = 1.22               # ~70 deg fata de directia de mers (+Y)
        START_BAR_MAX_LEN_M = 0.18           # Lungime maxima pt. marcajele de start
        START_BAR_MAX_X_M = 0.26             # Pozitie laterala maxima pt. linia de start
        MIN_LANE_WIDTH_M = 0.30              # Latime minima valida intre doua margini
        MAX_LANE_WIDTH_M = 0.85              # Latime maxima valida intre doua margini
        MAX_Y_DIFF_M = 0.14                  # Diferenta maxima de distanta intre stanga si dreapta
        MIN_PAIR_Y_M = 0.24                  # Floor for two-wall pairing before inner wall exits FOV
        MIN_LONGITUDINAL_TY = 0.35           # Guard against dividing by near-zero ty

        # Pasul 1: numaram segmentele longitudinale ca sa ignoram ramurile orizontale
        # din intersectii fara sa ramanem fara repere in curbele ac de par
        longitudinal_count = 0
        checked = 0
        for line in lines_info:
            if checked >= MAX_SEGMENTS:
                break
            checked += 1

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
            if seg_len < MIN_SEG_LEN_M or y1 < MIN_Y_M or y0 > MAX_START_Y_M:
                continue

            if abs(math.atan2(dx, dy)) <= HORIZ_ANGLE_RAD:
                longitudinal_count += 1

        # Pasul 2: selectam cea mai buna margine stanga si cea mai buna margine dreapta
        has_left = False
        best_left_cost = 1e9
        left_x = 0.0
        left_y = 0.0
        left_nx = 0.0
        left_ny = 0.0
        left_tx = 0.0
        left_ty = 0.0

        has_right = False
        best_right_cost = 1e9
        right_x = 0.0
        right_y = 0.0
        right_nx = 0.0
        right_ny = 0.0
        right_tx = 0.0
        right_ty = 0.0

        checked = 0
        for line in lines_info:
            if checked >= MAX_SEGMENTS:
                break
            checked += 1

            p0 = car.calibration_pattern.cam_coord_to_orto_m(line[1], line[2])
            p1 = car.calibration_pattern.cam_coord_to_orto_m(line[3], line[4])
            x0, y0 = p0[0], p0[1]
            x1, y1 = p1[0], p1[1]

            if y0 > y1:
                x0, x1 = x1, x0
                y0, y1 = y1, y0

            dx = x1 - x0
            dy = y1 - y0
            seg_len = math.sqrt(dx * dx + dy * dy)
            if seg_len < MIN_SEG_LEN_M or y1 < MIN_Y_M or y0 > MAX_START_Y_M:
                continue

            x_mid = 0.5 * (x0 + x1)
            abs_angle = abs(math.atan2(dx, dy))

            # Ignoram liniutele orizontale ale liniei de start din interiorul pistei
            if (
                abs_angle > HORIZ_ANGLE_RAD
                and seg_len < START_BAR_MAX_LEN_M
                and abs(x_mid) < START_BAR_MAX_X_M
            ):
                continue

            # Ignoram ramurile perpendiculare din intersectii cand avem pereti longitudinali
            if abs_angle > HORIZ_ANGLE_RAD and longitudinal_count > 0:
                continue

            # Ignoram segmentele care pornesc prea departe lateral (alte bucle ale pistei)
            if abs(x0) > MAX_BASE_X_M:
                continue

            # Evaluam segmentul in punctul cel mai apropiat de lookahead_y
            if lookahead_y <= y0:
                t = 0.0
            elif lookahead_y >= y1:
                t = 1.0
            elif dy > 1e-6:
                t = (lookahead_y - y0) / dy
            else:
                t = 0.5

            x_eval = x0 + t * dx
            y_eval = y0 + t * dy

            # Versorul tangentei (inainte) si normala unitara orientata spre dreapta
            tx = dx / seg_len
            ty = dy / seg_len
            nx = ty
            ny = -tx

            # Clasificare stanga/dreapta:
            # - pentru pereti orizontali (doar cand lipsesc cei longitudinali), sensul dx indica virajul
            # - pentru segmente normale, semnul capatului apropiat x0 evita inversarea in curbe
            if abs_angle > HORIZ_ANGLE_RAD:
                is_left = dx > 0.0
            else:
                is_left = x0 < 0.0

            # Cost mic = aproape de lookahead_y, aproape de pozitia normala a marginii si segment lung
            len_bonus = seg_len if seg_len < 0.5 else 0.5
            if is_left:
                cost = 2.0 * abs(y_eval - lookahead_y) + abs(x0 + HALF_TRACK_M) - 0.3 * len_bonus
                if cost < best_left_cost:
                    best_left_cost = cost
                    has_left = True
                    left_x = x_eval
                    left_y = y_eval
                    left_nx = nx
                    left_ny = ny
                    left_tx = tx
                    left_ty = ty
            else:
                cost = 2.0 * abs(y_eval - lookahead_y) + abs(x0 - HALF_TRACK_M) - 0.3 * len_bonus
                if cost < best_right_cost:
                    best_right_cost = cost
                    has_right = True
                    right_x = x_eval
                    right_y = y_eval
                    right_nx = nx
                    right_ny = ny
                    right_tx = tx
                    right_ty = ty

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

            # Daca marginile nu formeaza o banda coerenta, o pastram pe cea mai buna
            if best_left_cost <= best_right_cost:
                has_right = False
            else:
                has_left = False

            # Drop the border closer to exiting FOV or higher in cost
            if left_y < MIN_PAIR_Y_M:
                has_left = False
            elif right_y < MIN_PAIR_Y_M:
                has_right = False
            elif best_left_cost <= best_right_cost:
                has_right = False
            else:
                has_left = False

        if has_left:
            # Proiectam centrul la +0.275 m spre dreapta si avansam pe tangenta spre lookahead
            offset = HALF_TRACK_M
            if self.steer < -0.5 * MAX_CURVATURE:
                offset *= self.outer_wall_offset_scale
            cx = left_x + left_nx * offset
            cy = left_y + left_ny * offset
            adv = max(0.0, min(lookahead_y - cy, self.max_tangent_adv_m))
            return cx + left_tx * adv, cy + left_ty * adv

        if has_right:
            # Proiectam centrul la -0.275 m spre stanga si avansam pe tangenta spre lookahead
            offset = HALF_TRACK_M
            if self.steer > 0.5 * MAX_CURVATURE:
                offset *= self.outer_wall_offset_scale
            cx = right_x - right_nx * offset
            cy = right_y - right_ny * offset
            adv = max(0.0, min(lookahead_y - cy, self.max_tangent_adv_m))
            return cx + right_tx * adv, cy + right_ty * adv

        return None, None

    def observe(self, car, pixy2_info=None):
        """Called every camera frame (~60Hz) by carsim.py"""
        if pixy2_info is None:
            return

        dt = 1.0 / 60.0  # Assuming 60Hz camera frame rate

        vector_info, lines_info, intersection_info = pixy2_info

        lookahead_y = self._compute_lookahead_y(car.motor.state)

        # Target point on the lane center (rear-axle frame: +X right, +Y forward)
        target_x, target_y = self._compute_target_x(car, lines_info, lookahead_y)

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
            self.steer = max(-MAX_CURVATURE, min(raw_curvature, MAX_CURVATURE))
            self.speed = self._compute_target_speed(self.steer, target_x, target_y)

            self.prev_target_x = target_x

            if abs(self.steer) > 0.8 * MAX_CURVATURE:
                print(f"t={car.t:6.2f}  tx={target_x:+.3f} ty={target_y:.3f}  "
                      f"Ld={lookahead_y:.2f}  steer={self.steer:+.2f}  v={car.motor.state:.2f} ")
                print(f"steer_cmd={self.steer:+.2f} steer_act={car.steering.curvature_state:+.2f} tx={target_x:+.3f} ty={target_y:.3f}")
        else:
            # Line lost: hold the last steering for a few frames, then straighten
            self.lost_frames += 1
            self.prev_target_x = None
            self.d_error_filt = 0.0
            if self.lost_frames > self.hold_frames:
                self.steer *= 0.85
            self.speed = 0.25

        # Actualizeaza telemetria la fiecare cadru
        self.telemetry.update(
            error=target_x,
            steer=self.steer,
            speed=self.speed,
            intersection_info=intersection_info,
            car=car,
            lines_info=lines_info
        )

    def control(self, car):
        """Called every physics step (1000 Hz) by VirtualCar.step()."""
        car.set_course_reference(self.speed, self.steer)
        return True