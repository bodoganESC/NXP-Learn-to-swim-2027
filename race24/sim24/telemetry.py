import os
import csv
import math
from datetime import datetime


class Telemetry:
    def __init__(self, track_width_m=0.550, console_config=None, log_dir="logs"):
        self.track_half_width = track_width_m / 2.0
        self.dt = 1.0 / 60.0  # Frecventa observe() este 60 Hz
        self.sim_time = 0.0
        self.frame_count = 0

        # Configurare implicita pentru consola (ce se afiseaza in timpul rularii)
        self.console_config = {
            "show_error": True,            # Eroarea in metri si procentual (%)
            "show_kinematics": False,      # Viteza si curbura (steer)
            "show_center_status": True,    # Daca este pe centru si timpul acumulat
            "show_curve_events": True,     # Mesaj cand intra/iese dintr-o curba
            "show_intersections": True,    # Mesaj cand detecteaza o intersectie
            "show_lap_times": True,        # Mesaj cu timpul la finalul fiecarui lap
            "print_every_n_frames": 15     # Afiseaza starea curenta la fiecare 15 cadre
        }
        if console_config:
            self.console_config.update(console_config)

        # Praguri de detectie
        self.CENTER_TOLERANCE_M = 0.03     # +/- 3 cm fata de centru = "pe centru"
        self.CURVE_STEER_THRESH = 0.35     # Prag curbură (1/r) pentru curba
        self.DEBOUNCE_FRAMES = 5           # Cadre consecutive pt. confirmare eveniment
        self.MIN_LAP_TIME_S = 5.0          # Timp minim intre doua treceri peste start (evita dubla detectie)

        # Variabile de stare si statistici
        self.total_time_on_center = 0.0
        self.current_center_streak = 0.0
        self.max_center_streak = 0.0
        self.sum_abs_error = 0.0
        self.valid_frames = 0

        # Stare curbe (cu debounce)
        self.in_curve = False
        self._curve_counter = 0
        self.curve_count = 0
        self.current_curve_start = 0.0

        # Stare intersectii (cu debounce)
        self.in_intersection = False
        self._inter_counter = 0
        self.intersection_count = 0

        # Stare tururi (laps)
        self.current_lap = 1
        self.lap_start_time = 0.0
        self.lap_times = []
        self._on_start_line = False

        # Pregatire fisiere de output
        os.makedirs(log_dir, exist_ok=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(log_dir, f"telemetry_{timestamp}.csv")
        self.events_path = os.path.join(log_dir, f"events_{timestamp}.txt")

        self.csv_file = open(self.csv_path, mode="w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "sim_time_s", "lap", "error_m", "relative_error_pct", "on_center",
            "time_on_center_s", "steer_curvature", "speed_mps", "in_curve", "in_intersection"
        ])

        self.event_file = open(self.events_path, mode="w", encoding="utf-8")
        self._log_event(f"=== START SIMULARE ({timestamp}) ===")

    def _log_event(self, message, print_if_flag=None):
        """Scrie un eveniment in fisierul .txt si optional in consola."""
        line = f"[{self.sim_time:6.2f}s] {message}"
        self.event_file.write(line + "\n")
        self.event_file.flush()
        if print_if_flag and self.console_config.get(print_if_flag, False):
            print(line)

    def _detect_start_line(self, car, lines_info):
        """Detecteaza marcajele orizontale ale liniei de start/finish in fata masinii."""
        if car is None or not lines_info or getattr(car.calibration_pattern, "M", None) is None:
            return False

        for line in lines_info[:16]:
            p0 = car.calibration_pattern.cam_coord_to_orto_m(line[1], line[2])
            p1 = car.calibration_pattern.cam_coord_to_orto_m(line[3], line[4])
            dx = p1[0] - p0[0]
            dy = p1[1] - p0[1]
            seg_len = math.hypot(dx, dy)
            if seg_len < 0.04:
                continue

            abs_angle = abs(math.atan2(dx, dy))
            x_mid = 0.5 * (p0[0] + p1[0])
            y_mid = 0.5 * (p0[1] + p1[1])

            # Aceleasi criterii ca in team_driver.py pentru liniutele de start,
            # dar doar cand ajung aproape de botul masinii (0.12m .. 0.35m)
            if (
                abs_angle > 1.22
                and seg_len < 0.18
                and abs(x_mid) < 0.26
                and 0.12 <= y_mid <= 0.35
            ):
                return True
        return False

    def update(self, error, steer, speed, intersection_info=None, car=None, lines_info=None):
        """Apelata la fiecare cadru din observe()."""
        self.frame_count += 1
        # Folosim timpul exact din simulator (car.t) daca este disponibil
        if car is not None and hasattr(car, "t"):
            self.sim_time = float(car.t)
        else:
            self.sim_time += self.dt

        has_line = error is not None
        err_val = error if has_line else 0.0
        rel_error_pct = (abs(err_val) / self.track_half_width) * 100.0 if has_line else 100.0

        # 0. Verificare trecere linie de start/finish (LAP)
        sees_start = self._detect_start_line(car, lines_info)
        if sees_start and not self._on_start_line:
            self._on_start_line = True
            elapsed_lap = self.sim_time - self.lap_start_time
            if elapsed_lap >= self.MIN_LAP_TIME_S:
                self.lap_times.append(elapsed_lap)
                self._log_event(
                    f"LAP #{self.current_lap} FINALIZAT | Timp tur: {elapsed_lap:.2f} s",
                    "show_lap_times"
                )
                self.current_lap += 1
                self.lap_start_time = self.sim_time
        elif not sees_start:
            self._on_start_line = False

        # 1. Monitorizare timp pe linia de centru
        on_center = has_line and (abs(err_val) <= self.CENTER_TOLERANCE_M)
        if has_line:
            self.valid_frames += 1
            self.sum_abs_error += abs(err_val)

        if on_center:
            self.total_time_on_center += self.dt
            self.current_center_streak += self.dt
            if self.current_center_streak > self.max_center_streak:
                self.max_center_streak = self.current_center_streak
        else:
            self.current_center_streak = 0.0

        # 2. Detectie intrare / iesire din CURBA
        is_curving_now = abs(steer) >= self.CURVE_STEER_THRESH
        if is_curving_now and not self.in_curve:
            self._curve_counter += 1
            if self._curve_counter >= self.DEBOUNCE_FRAMES:
                self.in_curve = True
                self.curve_count += 1
                self.current_curve_start = self.sim_time - (self.DEBOUNCE_FRAMES * self.dt)
                direction = "STANGA" if steer > 0 else "DREAPTA"
                self._log_event(
                    f"CURBA #{self.curve_count} ({direction}) - Intrare | Eroare: {err_val:+.3f}m ({rel_error_pct:.1f}%)",
                    "show_curve_events"
                )
        elif not is_curving_now and self.in_curve:
            self._curve_counter -= 1
            if self._curve_counter <= 0:
                self.in_curve = False
                self._curve_counter = 0
                duration = self.sim_time - self.current_curve_start
                self._log_event(
                    f"CURBA #{self.curve_count} - Iesire (Durata: {duration:.2f}s)",
                    "show_curve_events"
                )
        else:
            self._curve_counter = self.DEBOUNCE_FRAMES if self.in_curve else 0

        # 3. Detectie INTERSECTIE (din datele Pixy2)
        has_intersection = bool(intersection_info)
        if has_intersection and not self.in_intersection:
            self._inter_counter += 1
            if self._inter_counter >= 2:
                self.in_intersection = True
                self.intersection_count += 1
                self._log_event(
                    f"INTERSECTIE #{self.intersection_count} detectata | Eroare: {err_val:+.3f}m",
                    "show_intersections"
                )
        elif not has_intersection and self.in_intersection:
            self._inter_counter -= 1
            if self._inter_counter <= 0:
                self.in_intersection = False
                self._inter_counter = 0

        # 4. Scriere in CSV (la fiecare cadru)
        self.csv_writer.writerow([
            f"{self.sim_time:.3f}",
            self.current_lap,
            f"{err_val:.4f}" if has_line else "NaN",
            f"{rel_error_pct:.2f}",
            int(on_center),
            f"{self.total_time_on_center:.2f}",
            f"{steer:.3f}",
            f"{speed:.2f}",
            int(self.in_curve),
            int(self.in_intersection)
        ])

        # 5. Afisare modulara in consola
        n = self.console_config.get("print_every_n_frames", 15)
        if n > 0 and (self.frame_count % n == 0):
            self._print_console_status(err_val, rel_error_pct, has_line, on_center, steer, speed)

    def _print_console_status(self, err_val, rel_error_pct, has_line, on_center, steer, speed):
        parts = [f"T:{self.sim_time:5.1f}s (Lap {self.current_lap})"]

        if self.console_config.get("show_error"):
            if has_line:
                parts.append(f"Err:{err_val:+.3f}m ({rel_error_pct:4.1f}%)")
            else:
                parts.append("Err: LINIE PIERDUTA")

        if self.console_config.get("show_center_status"):
            status = "DA" if on_center else "NU"
            pct_center = (self.total_time_on_center / self.sim_time * 100) if self.sim_time > 0 else 0
            parts.append(f"Centru:{status} ({self.total_time_on_center:.1f}s / {pct_center:.0f}%)")

        if self.console_config.get("show_kinematics"):
            parts.append(f"V:{speed:.2f}m/s | Steer:{steer:+.2f}")

        if len(parts) > 1:
            print(" | ".join(parts))

    def close(self):
        """Salveaza sumarul final si inchide fisierele."""
        if self.csv_file.closed:
            return

        avg_err = (self.sum_abs_error / self.valid_frames) if self.valid_frames > 0 else 0.0
        pct_center = (self.total_time_on_center / self.sim_time * 100.0) if self.sim_time > 0 else 0.0

        if self.lap_times:
            laps_detail = "\n".join(
                f"  - Lap {i + 1}: {t:.2f} s" for i, t in enumerate(self.lap_times)
            )
            best_lap_str = f"{min(self.lap_times):.2f} s (Lap {self.lap_times.index(min(self.lap_times)) + 1})"
        else:
            laps_detail = "  Niciun lap complet inregistrat"
            best_lap_str = "-"

        summary = (
            f"\n=== SUMAR RULARE ===\n"
            f"Durata totala simulare : {self.sim_time:.2f} s\n"
            f"Tururi complete (laps) : {len(self.lap_times)}\n"
            f"Cel mai rapid lap      : {best_lap_str}\n"
            f"Timpi pe fiecare lap   :\n{laps_detail}\n"
            f"Timp pe linia de centru: {self.total_time_on_center:.2f} s ({pct_center:.1f}%)\n"
            f"Cea mai lunga secventa : {self.max_center_streak:.2f} s\n"
            f"Eroare medie absoluta  : {avg_err:.4f} m ({(avg_err/self.track_half_width)*100:.1f}%)\n"
            f"Curbe parcurse         : {self.curve_count}\n"
            f"Intersectii traversate : {self.intersection_count}\n"
        )
        self.event_file.write(summary)
        self.event_file.close()
        self.csv_file.close()
        print(summary)

    def __del__(self):
        self.close()