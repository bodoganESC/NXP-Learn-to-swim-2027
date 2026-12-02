import math
from model import Driver

TRACK_WIDTH_M = 0.550   # Full track width in meters
MIN_TURN_RADIUS_M = 0.47    # SteeringAckerman min_radius
MAX_CURVATURE = 1.0 / MIN_TURN_RADIUS_M
BASE_SPEED_MPS = 1.0    # max = 5.0 in Traction

class TeamDriver(Driver):
    def __init__(self, start_info):
        super().__init__(start_info)
        self.speed = 0.0    # m/s
        self.steer = 0.0    # curvature 1/r (0 = straight, + = left, - = right)

        # Dynamic lookahead bounds
        self.lookahead_min_m = 0.30
        self.lookahead_max_m = 0.55
        self.lookahead_clamp_max_m = 0.58
        self.v_ref_min_mps = 0.45
        self.v_ref_max_mps = 1.25
        self.steer_lookahead_weight = 0.85

        # Pure Pursuit + filtered derivative damping
        self.k_pp = 1.10    # Pure pursuit gain (Adjusted geometrically to overshoot)
        self.kd = 0.8  # Derivative gain (amortizeaza oscilatiile)
        self.d_alpha = 0.45
        self.max_tangent_adv_m = 0.14

        # Controller state
        self.prev_error = None
        self.d_error_filt = 0.0


    def _compute_lookahead_y(self, actual_speed_mps):
        """Continuous lookahead distance L_d in [0.30, 0.58] m."""
        v_span = self.v_ref_max_mps - self.v_ref_min_mps
        u_v = (actual_speed_mps - self.v_ref_min_mps) / v_span
        u_v = max(0.0, min(u_v, 1.0))   # Normalized velocity factor

        steer_ratio = min(abs(self.steer) / MAX_CURVATURE, 1.0)
        authority = u_v * (1.0 - self.steer_lookahead_weight * steer_ratio)

        ld = self.lookahead_min_m + (self.lookahead_max_m - self.lookahead_min_m) * authority
        return max(self.lookahead_min_m, min(ld, self.lookahead_clamp_max_m))

    # Functie izolata de target speed pentru Andrei sa implementeze speed scheduler
    def _compute_target_speed(self, steer_curvature, target_x, target_y):
        """Isolated speed boundry for longitudinal profile integration"""
        steer_ratio = min(abs(steer_curvature) / MAX_CURVATURE, 1.0)
        v_max = 1.15
        v_min = 0.48
        return v_max - (v_max - v_min) * (steer_ratio ** 1.5)
    
    def _compute_target_x(self, car, lines_info):
        """
        Calculeaza pozitia laterala tinta target_x (m) fata de puntea spate
        (negativ = stanga, pozitiv = dreapta), selectand cea mai buna margine
        stanga si/sau dreapta la distanta de lookahead.
        """
        if not lines_info or car.calibration_pattern.M is None:
            return None

        HALF_TRACK_M = TRACK_WIDTH_M * 0.5   # 0.275 m (jumatate din latimea pistei)
        MAX_SEGMENTS = 16                    # Limita fixa de segmente (portare in C)
        MIN_SEG_LEN_M = 0.06                 # Ignora segmentele scurte de zgomot
        MIN_Y_M = 0.12                       # Ignora segmente prea aproape de masina
        MAX_START_Y_M = 1.10                 # Ignora segmente care incep prea departe
        MAX_BASE_X_M = 0.75                  # Respinge alte portiuni de pista din lateral
        LOOKAHEAD_Y_M = 0.50                 # Distanta in fata la care evaluam banda
        HORIZ_ANGLE_RAD = 1.22               # ~70 deg fata de directia de mers (+Y)
        START_BAR_MAX_LEN_M = 0.18           # Lungime maxima pt. marcajele de start
        START_BAR_MAX_X_M = 0.26             # Pozitie laterala maxima pt. linia de start
        MIN_LANE_WIDTH_M = 0.30              # Latime minima valida intre doua margini
        MAX_LANE_WIDTH_M = 0.85              # Latime maxima valida intre doua margini
        MAX_Y_DIFF_M = 0.25                  # Diferenta maxima de distanta intre stanga si dreapta
        MAX_TANGENT_ADV_M = 0.25             # Avans pe tangenta in curbe stranse cu 1 margine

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

        has_right = False
        best_right_cost = 1e9
        right_x = 0.0
        right_y = 0.0
        right_nx = 0.0
        right_ny = 0.0
        right_tx = 0.0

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

            # Evaluam segmentul in punctul cel mai apropiat de LOOKAHEAD_Y_M
            if LOOKAHEAD_Y_M <= y0:
                t = 0.0
            elif LOOKAHEAD_Y_M >= y1:
                t = 1.0
            elif dy > 1e-6:
                t = (LOOKAHEAD_Y_M - y0) / dy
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

            # Cost mic = aproape de LOOKAHEAD_Y_M, aproape de pozitia normala a marginii si segment lung
            len_bonus = seg_len if seg_len < 0.5 else 0.5
            if is_left:
                cost = 2.0 * abs(y_eval - LOOKAHEAD_Y_M) + abs(x0 + HALF_TRACK_M) - 0.3 * len_bonus
                if cost < best_left_cost:
                    best_left_cost = cost
                    has_left = True
                    left_x = x_eval
                    left_y = y_eval
                    left_nx = nx
                    left_ny = ny
                    left_tx = tx
            else:
                cost = 2.0 * abs(y_eval - LOOKAHEAD_Y_M) + abs(x0 - HALF_TRACK_M) - 0.3 * len_bonus
                if cost < best_right_cost:
                    best_right_cost = cost
                    has_right = True
                    right_x = x_eval
                    right_y = y_eval
                    right_nx = nx
                    right_ny = ny
                    right_tx = tx

        # Pasul 3: calculam centrul benzii din cele 2 margini sau din singura margine valida
        if has_left and has_right:
            lane_width = right_x - left_x
            if (
                MIN_LANE_WIDTH_M <= lane_width <= MAX_LANE_WIDTH_M
                and abs(left_y - right_y) <= MAX_Y_DIFF_M
            ):
                return 0.5 * (left_x + right_x)

            # Daca marginile nu formeaza o banda coerenta, o pastram pe cea mai buna
            if best_left_cost <= best_right_cost:
                has_right = False
            else:
                has_left = False

        if has_left:
            # Proiectam centrul la +0.275 m spre dreapta si avansam pe tangenta spre lookahead
            cx = left_x + left_nx * HALF_TRACK_M
            cy = left_y + left_ny * HALF_TRACK_M
            adv = LOOKAHEAD_Y_M - cy
            if adv < 0.0:
                adv = 0.0
            elif adv > MAX_TANGENT_ADV_M:
                adv = MAX_TANGENT_ADV_M
            return cx + left_tx * adv

        if has_right:
            # Proiectam centrul la -0.275 m spre stanga si avansam pe tangenta spre lookahead
            cx = right_x - right_nx * HALF_TRACK_M
            cy = right_y - right_ny * HALF_TRACK_M
            adv = LOOKAHEAD_Y_M - cy
            if adv < 0.0:
                adv = 0.0
            elif adv > MAX_TANGENT_ADV_M:
                adv = MAX_TANGENT_ADV_M
            return cx + right_tx * adv

        return None

    # Andrei o sa se ocupe de partea de control, aici doar am implementat un P controller simplu pentru a demonstra cum se poate folosi pixy2_info pentru a calcula steer si speed.
    # Va trebui sa implementezi un PID controller (ai deja functia facuta in model.py sau in carsim.py) si sa modifici parametrii, vezi daca e mai bun PD fata de PID
    def observe(self, car, pixy2_info = None):
        """Called every camera frame (~60Hz) by carsim.py"""
        if pixy2_info is None:
            return

        vector_info, lines_info, intersection_info = pixy2_info

        target_x = self._compute_target_x(car, lines_info)

        if target_x is not None:
            # Eroarea este direct target_x (vrem ca target_x sa fie 0.0, adica pe centrul masinii)
            error = target_x
            dt = 1.0 / 60.0  # observe() este apelata la ~60Hz

            # 1. Proportional
            P = self.kp * error

            # 2. Integral (cu protectie anti-windup)
            self.integral += error * dt
            self.integral = max(-0.5, min(self.integral, 0.5))
            I = self.ki * self.integral

            # 3. Derivativ
            if self.prev_error is None:
                derivative = 0.0
            else:
                derivative = (error - self.prev_error) / dt
            D = self.kd * derivative

            # Atentie la semn: minus (-) pentru ca target_x > 0 (dreapta) cere curbura negativa
            raw_curvature = -(P + I + D)
            
            # Limitam curbura la maximul fizic al sasiului (SteeringAckerman)
            self.steer = max(-MAX_CURVATURE, min(raw_curvature, MAX_CURVATURE))

            # Optional: incetinire usoara in curbe stranse in functie de cat de mult brachezi
            steer_ratio = abs(self.steer) / MAX_CURVATURE
            self.speed = BASE_SPEED_MPS * (1.0 - 0.35 * steer_ratio)

            # Salvam eroarea pentru cadrul urmator
            self.prev_error = error
        else:
            # Daca pierdem linia, resetam memoria PID-ului ca sa nu bruscheze cand o regaseste
            self.prev_error = None
            self.integral = 0.0
            self.speed = 0.2
            self.steer = 0.0

    def control(self, car):
        """Called every physics step (1000 Hz) by VirtualCar.step()."""
        car.set_course_reference(self.speed, self.steer)
        return True