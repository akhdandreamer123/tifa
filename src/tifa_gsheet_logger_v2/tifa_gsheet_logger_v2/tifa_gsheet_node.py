#!/usr/bin/env python3
"""
TIFA Google Sheets Logger Node — v3.0
=====================================
Perubahan besar dari v2.1 (BREAKING — hanya untuk layout sheet BARU):

  1. REMAP KOLOM sesuai layout V1 baru (lihat tabel di bawah)
  2. HAPUS logic Run-Leg (skema baru: 1 run = 1 goal, Home→Table_X→Home)
     Label jadi R001, R002, ... (tanpa -L#)
  3. MODE ISI BARIS PRE-PLANNED:
     Sheet sudah berisi test plan (Kode Uji, Obstacle Count terisi
     duluan). Node MENCARI baris pertama yang Kode_Uji terisi
     tapi EKF_Distance kosong, lalu mengisi HANYA kolom milik node.
     Tidak pernah menimpa kolom manual/formula/pre-filled.
  6. NEW: Goal Target (H) diisi OTOMATIS dari goal_id perintah OP
     di topik /tifa/ws_in. Leg pulang (auto-return home) TIDAK ditulis.
  4. NEW: Min_LiDAR_Front_m dari /scan_filtered
     - Sektor depan ±45° (konfigurable)
     - front_offset_rad untuk koreksi mounting LiDAR
  5. HAPUS parameter planner/load/koneksi/goal_sequence (tidak dipakai
     di skema V1 baru — semua dikunci, tercatat di header sheet)

Layout kolom sheet V1 BARU (1-based):
  A  No              ← node (R001, R002, ...)
  B  Tanggal         ← node
  C  Kode Uji        ← PRE-FILLED (C0/C1/C3/C5) — node TIDAK menulis,
                        dipakai sebagai PENANDA baris antrian
  D  Obstacle Count  ← PRE-FILLED — node TIDAK menulis
  E  Battery Start   ← node
  F  Battery End     ← node
  G  Battery Drop    ← node (E-F)
  H  Goal Target     ← node (goal_id dari OP di /tifa/ws_in)
  I  EKF Distance    ← node
  J  Waktu Sistem    ← node
  K  Replanning      ← node
  L  Avg Velocity    ← node
  M  Max Velocity    ← node
  N  Min_LiDAR_Front ← node (BARU)
  O  Waktu Stopwatch ← MANUAL
  P  Error Waktu     ← FORMULA
  Q  Kecepatan Aktual← FORMULA
  R  Error Kecepatan ← FORMULA
  S  Success         ← node (Nav2 raw TRUE/FALSE)
  T  Status          ← node (VALID/INVALID)
  U  Success Composite ← FORMULA
  V  Notes           ← MANUAL

Run:
  ros2 run tifa_gsheet_logger tifa_gsheet_logger_v3
  # kalau LiDAR terbalik (cek prosedur verifikasi):
  ros2 run tifa_gsheet_logger tifa_gsheet_logger_v3 --ros-args -p front_offset_rad:=3.14159
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import LaserScan
from action_msgs.msg import GoalStatusArray
from std_msgs.msg import String

import gspread
from google.oauth2.service_account import Credentials

import math
import os
import time
import json as pyjson
from datetime import datetime

# ── Kolom indices (1-based) — layout V1 BARU ──────────────────
COL_NO         = 1   # A  node
COL_TANGGAL    = 2   # B  node
COL_KODE       = 3   # C  PRE-FILLED — penanda antrian
COL_OBSTACLE   = 4   # D  PRE-FILLED
COL_BAT_START  = 5   # E  node
COL_BAT_END    = 6   # F  node
COL_BAT_DROP   = 7   # G  node
COL_GOAL_TGT   = 8   # H  node — goal_id dari /tifa/ws_in
COL_EKF        = 9   # I  node — penanda "baris sudah terisi"
COL_WSYS       = 10  # J  node
COL_REPLAN     = 11  # K  node
COL_AVG_VEL    = 12  # L  node
COL_MAX_VEL    = 13  # M  node
COL_MIN_LIDAR  = 14  # N  node (BARU)
COL_STOPWATCH  = 15  # O  MANUAL
# P, Q, R = 16,17,18 → FORMULA, node tidak menyentuh
COL_SUCCESS    = 19  # S  node
COL_STATUS     = 20  # T  node
# U = 21 → FORMULA Success Composite
# V = 22 → MANUAL Notes

DATA_START_ROW  = 5
MAX_WRITE_RETRY = 3

SHEET_NAME = "V1_Kepadatan_rev"   # v3 khusus V1; V2/V7 nanti layout sendiri


class TifaGSheetLoggerV3(Node):

    def __init__(self):
        super().__init__("tifa_gsheet_logger_v3")

        # ── Parameters ─────────────────────────────────────────
        self.declare_parameter("spreadsheet_id",
            "1UXD4VQjxTXkYz-Tk_n6YmpVkaPC2Bte_jy2t2IE1UCo")
        self.declare_parameter("credentials_path",
            os.path.expanduser(
                "~/tifav2_ws/src/tifa_gsheet_logger_v2/credentials.json"))
        # Sektor depan: setengah lebar sektor, default 45° = pi/4
        self.declare_parameter("front_half_angle_rad", math.pi / 4)
        # Offset kalau mounting LiDAR tidak 0°=depan robot.
        # 0.0 = angle 0 LiDAR menghadap depan robot
        # 3.14159 = LiDAR terbalik 180°
        self.declare_parameter("front_offset_rad", 0.0)

        self.spreadsheet_id = self.get_parameter("spreadsheet_id").value
        self.creds_path     = self.get_parameter("credentials_path").value
        self.front_half     = self.get_parameter("front_half_angle_rad").value
        self.front_offset   = self.get_parameter("front_offset_rad").value

        # ── Navigation state ────────────────────────────────────
        self.goal_active         = False
        self.goal_ending         = False
        self.start_pose_captured = False
        self.run_counter         = 0
        self.start_time          = None
        self.ekf_distance        = 0.0
        self.replan_count        = 0
        self.prev_x              = 0.0
        self.prev_y              = 0.0
        self.first_odom          = True
        self.real_vel_list       = []
        self.current_goal_uid    = None

        # ── Goal target dari /tifa/ws_in ───────────────────────
        self.goal_id_queue       = []     # goal_name/goal_id OP yang belum dieksekusi
        self.active_goal_id      = None   # legacy fallback untuk goal target
        self.active_goal_name    = None   # goal_name milik run yang berjalan
        self.is_home_leg         = False  # run internal (auto-return home)?

        # ── Min LiDAR front state ───────────────────────────────
        self.min_lidar_front     = float("inf")
        self.scan_idx_lo         = None   # dihitung sekali dari scan pertama
        self.scan_idx_hi         = None
        self.scan_wraps          = False  # sektor depan melewati ujung array?

        # ── Battery state ───────────────────────────────────────
        self.battery_current   = -1.0
        self.battery_start_val = -1.0
        self.battery_end_val   = -1.0

        # ── Google Sheets ───────────────────────────────────────
        self.worksheet = None
        self._connect_sheets()

        # ── Subscribers ─────────────────────────────────────────
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)

        self.create_subscription(Path, "/plan",
            self.plan_callback, 10)
        self.create_subscription(Odometry, "/odometry/filtered",
            self.odom_callback, 50)
        self.create_subscription(GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self.status_callback, 10)
        self.create_subscription(String,
            "/tifa/sensor/battery",
            self.battery_callback, 10)
        self.create_subscription(LaserScan, "/scan_filtered",
            self.scan_callback, qos_sensor)
        self.create_subscription(String, "/tifa/ws_in",
            self.ws_in_callback, 10)
        self.goal_name_pub = self.create_publisher(String, "/tifa/goal_name", 10)

        self.get_logger().info(
            f"TIFA GSheet Logger v3.0 | Sheet: {SHEET_NAME} | "
            f"Front sector: ±{math.degrees(self.front_half):.0f}° "
            f"offset {math.degrees(self.front_offset):.0f}°")

    # ══════════════════════════════════════════════════════════
    # Sheets
    # ══════════════════════════════════════════════════════════

    def _connect_sheets(self):
        try:
            scopes = [
                "https://www.googleapis.com/auth/spreadsheets",
                "https://www.googleapis.com/auth/drive",
            ]
            creds = Credentials.from_service_account_file(
                self.creds_path, scopes=scopes)
            client = gspread.authorize(creds)
            sp = client.open_by_key(self.spreadsheet_id)
            self.worksheet = sp.worksheet(SHEET_NAME)
            self.get_logger().info(f"Terhubung ke Sheets → {SHEET_NAME}")
            self._sync_run_counter()
        except FileNotFoundError:
            self.get_logger().error(
                f"Credentials tidak ditemukan: {self.creds_path}")
        except Exception as e:
            self.get_logger().error(f"Gagal konek ke Sheets: {e}")

    def _sync_run_counter(self):
        """Lanjutkan nomor run dari kolom A (format R###)."""
        try:
            col_a = self.worksheet.col_values(COL_NO)
            nums = []
            for v in col_a[DATA_START_ROW - 1:]:
                v = str(v).strip()
                if v.startswith("R") and v[1:].isdigit():
                    nums.append(int(v[1:]))
            if nums:
                self.run_counter = max(nums)
            self.get_logger().info(
                f"Run counter dilanjutkan dari: R{self.run_counter:03d}")
        except Exception as e:
            self.get_logger().warn(f"Sync run counter gagal: {e}")

    def _find_next_planned_row(self):
        """
        Cari baris antrian berikutnya:
        Kode_Uji (C) TERISI dan EKF_Distance (I) KOSONG.
        Return row index (1-based) atau None.
        """
        try:
            col_kode = self.worksheet.col_values(COL_KODE)
            col_ekf  = self.worksheet.col_values(COL_EKF)
            n = len(col_kode)
            for i in range(DATA_START_ROW - 1, n):
                kode_filled = str(col_kode[i]).strip() != ""
                ekf_empty = (i >= len(col_ekf)
                             or str(col_ekf[i]).strip() == "")
                if kode_filled and ekf_empty:
                    return i + 1  # 1-based
            return None
        except Exception as e:
            self.get_logger().error(f"Gagal cari baris antrian: {e}")
            return None

    # ══════════════════════════════════════════════════════════
    # Battery
    # ══════════════════════════════════════════════════════════

    def battery_callback(self, msg: String):
        try:
            outer = pyjson.loads(msg.data)
            if outer.get("code") != "BATTERY":
                return
            inner = outer.get("data", {})
            if isinstance(inner, str):
                inner = pyjson.loads(inner)
            pct = inner.get("battery_percent", -1.0)
            if pct >= 0:
                self.battery_current = float(pct)
        except Exception as e:
            self.get_logger().debug(f"battery parse error: {e}")

    # ══════════════════════════════════════════════════════════
    # WS_IN — tangkap goal_id dari perintah OP
    # ══════════════════════════════════════════════════════════

    def ws_in_callback(self, msg: String):
        try:
            outer = pyjson.loads(msg.data)
            code = outer.get("code")
            data = outer.get("data", {})

            if code == "OP":
                # antri semua goal_name sesuai urutan tray_tasks
                for task in data.get("tray_tasks", []):
                    goal_name = task.get("goal_name")
                    if goal_name is None or str(goal_name).strip() == "":
                        goal_name = task.get("label")
                    if goal_name is None:
                        goal_name = task.get("goal_id")
                    if goal_name is not None:
                        goal_name_text = str(goal_name)
                        self.goal_id_queue.append(goal_name_text)
                        self.get_logger().info(
                            f"OP: antri goal_name={goal_name_text} "
                            f"(antrian: {len(self.goal_id_queue)})")

            elif code == "MOVE":
                # MOVE manual tidak membawa goal_name.
                # HOMEBASE/CHARGE = operator memaksa pulang → misi batal.
                if data.get("type") in ("HOMEBASE", "CHARGE"):
                    if self.goal_id_queue:
                        self.get_logger().warn(
                            f"MOVE {data.get('type')} → antrian goal_name "
                            f"({len(self.goal_id_queue)}) dikosongkan")
                    self.goal_id_queue = []
                    self.active_goal_name = None
                    self.active_goal_id = None
        except Exception as e:
            self.get_logger().debug(f"ws_in parse error: {e}")

    # ══════════════════════════════════════════════════════════
    # LiDAR — min range sektor depan
    # ══════════════════════════════════════════════════════════

    def _compute_scan_indices(self, msg: LaserScan):
        """
        Hitung index sektor depan SEKALI dari metadata scan pertama.
        Sektor = [front_offset - front_half, front_offset + front_half]
        dalam frame angular LiDAR.
        """
        def angle_to_idx(angle):
            # normalisasi ke [angle_min, angle_max]
            while angle > msg.angle_max:
                angle -= 2 * math.pi
            while angle < msg.angle_min:
                angle += 2 * math.pi
            return int(round((angle - msg.angle_min) / msg.angle_increment))

        n = len(msg.ranges)
        lo = angle_to_idx(self.front_offset - self.front_half)
        hi = angle_to_idx(self.front_offset + self.front_half)
        lo = max(0, min(n - 1, lo))
        hi = max(0, min(n - 1, hi))

        if lo <= hi:
            self.scan_wraps = False
            self.scan_idx_lo, self.scan_idx_hi = lo, hi
        else:
            # sektor melewati batas array (mis. offset 180° dgn
            # angle_min=-pi): ambil [lo..n-1] + [0..hi]
            self.scan_wraps = True
            self.scan_idx_lo, self.scan_idx_hi = lo, hi

        self.get_logger().info(
            f"Sektor depan LiDAR: idx {lo}..{hi} "
            f"(wraps={self.scan_wraps}, total {n} points)")

    def scan_callback(self, msg: LaserScan):
        if not self.goal_active:
            return
        if self.scan_idx_lo is None:
            self._compute_scan_indices(msg)

        if self.scan_wraps:
            sector = list(msg.ranges[self.scan_idx_lo:]) + \
                     list(msg.ranges[:self.scan_idx_hi + 1])
        else:
            sector = msg.ranges[self.scan_idx_lo:self.scan_idx_hi + 1]

        valid = [r for r in sector
                 if msg.range_min < r < msg.range_max]
        if valid:
            m = min(valid)
            if m < self.min_lidar_front:
                self.min_lidar_front = m

    # ══════════════════════════════════════════════════════════
    # Navigation callbacks
    # ══════════════════════════════════════════════════════════

    def plan_callback(self, msg: Path):
        if not self.goal_active:
            return
        self.replan_count += 1

    def odom_callback(self, msg: Odometry):
        if not self.goal_active:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if not self.start_pose_captured:
            self.prev_x, self.prev_y = x, y
            self.start_pose_captured = True
        if not self.first_odom:
            self.ekf_distance += math.hypot(
                x - self.prev_x, y - self.prev_y)
        self.prev_x, self.prev_y = x, y
        self.first_odom = False
        self.real_vel_list.append(msg.twist.twist.linear.x)

    def status_callback(self, msg: GoalStatusArray):
        for s in msg.status_list:
            uid = bytes(s.goal_info.goal_id.uuid).hex()

            if s.status == 2 and not self.goal_active:
                self.current_goal_uid = uid
                self._start_goal()

            elif (s.status == 4 and self.goal_active
                  and not self.goal_ending
                  and uid == self.current_goal_uid):
                self.goal_ending = True
                self._end_goal(success=True)

            elif (s.status == 6 and self.goal_active
                  and not self.goal_ending
                  and uid == self.current_goal_uid):
                self.goal_ending = True
                self._end_goal(success=False)

            elif (s.status == 5 and self.goal_active
                  and not self.goal_ending
                  and uid == self.current_goal_uid):
                self.goal_ending = True
                self.get_logger().warn(
                    "Goal dibatalkan (CANCELED) → tidak ditulis ke Sheets")
                self._reset_goal_state()

    # ══════════════════════════════════════════════════════════
    # Goal logic — 1 run = 1 goal (Home → Table_X → Home)
    # ══════════════════════════════════════════════════════════

    def _start_goal(self):
        self.goal_active         = True
        self.goal_ending         = False
        self.start_time          = self.get_clock().now()
        self.ekf_distance        = 0.0
        self.replan_count        = 0
        self.first_odom          = True
        self.start_pose_captured = False
        self.real_vel_list       = []
        self.min_lidar_front     = float("inf")
        self.battery_start_val   = self.battery_current

        if self.goal_id_queue:
            self.active_goal_name = self.goal_id_queue.pop(0)
            self.active_goal_id = self.active_goal_name
            self.is_home_leg = False
            # nomor run hanya dipakai leg yang ditulis ke sheet
            self.run_counter += 1
        else:
            # tidak ada OP menunggu → goal internal robot_api
            # (auto-return home setelah antrian habis)
            self.active_goal_name = None
            self.active_goal_id = None
            self.is_home_leg = True

        bat = (f"{self.battery_start_val:.1f}%"
               if self.battery_start_val >= 0 else "N/A")
        goal_label = self.active_goal_name or self.active_goal_id or "N/A"
        if self.is_home_leg:
            self.get_logger().info(
                f"Leg pulang (internal) mulai | Bat: {bat}")
        else:
            self.get_logger().info(
                f"Run R{self.run_counter:03d} mulai | "
                f"Goal: {goal_label} | Bat: {bat}")
            msg = String()
            msg.data = goal_label
            self.goal_name_pub.publish(msg)

    def _end_goal(self, success: bool):
        if self.is_home_leg:
            self.get_logger().info(
                "Leg pulang selesai → tidak ditulis ke Sheets")
            self._reset_goal_state()
            return

        duration = (
            self.get_clock().now() - self.start_time).nanoseconds / 1e9
        avg_vel = (sum(self.real_vel_list) / len(self.real_vel_list)
                   if self.real_vel_list else 0.0)
        max_vel = max(self.real_vel_list) if self.real_vel_list else 0.0

        self.battery_end_val = self.battery_current
        bat_drop = (
            round(self.battery_start_val - self.battery_end_val, 2)
            if self.battery_start_val >= 0 and self.battery_end_val >= 0
            else -1.0)

        min_lidar = (round(self.min_lidar_front, 3)
                     if self.min_lidar_front != float("inf") else "")

        label  = f"R{self.run_counter:03d}"
        status = "VALID" if success else "INVALID"

        self._write_to_sheets(
            label, duration, avg_vel, max_vel,
            self.battery_start_val, self.battery_end_val, bat_drop,
            min_lidar, success, status)

        self.get_logger().info(
            f"{label} selesai | EKF: {self.ekf_distance:.3f}m | "
            f"t: {duration:.2f}s | Replan: {self.replan_count} | "
            f"MinLidar: {min_lidar}m | "
            f"{'✓' if success else '✗'} {status}")

        self._reset_goal_state()

    def _reset_goal_state(self):
        self.goal_active      = False
        self.goal_ending      = False
        self.current_goal_uid = None
        self.active_goal_name = None
        self.active_goal_id   = None
        self.is_home_leg      = False

    # ══════════════════════════════════════════════════════════
    # Write — isi baris pre-planned, per kolom, tidak menimpa
    # ══════════════════════════════════════════════════════════

    def _write_to_sheets(self, label, duration, avg_vel, max_vel,
                         bat_s, bat_e, bat_d, min_lidar,
                         success, status):
        if self.worksheet is None:
            self.get_logger().warn("Sheets tidak tersambung → CSV fallback")
            self._fallback_csv(label, duration, avg_vel, max_vel,
                               bat_s, bat_e, bat_d, min_lidar,
                               success, status)
            return

        def fb(v):
            return round(v, 1) if v >= 0 else "N/A"

        for attempt in range(1, MAX_WRITE_RETRY + 1):
            try:
                row = self._find_next_planned_row()
                if row is None:
                    self.get_logger().error(
                        "Tidak ada baris antrian tersisa "
                        "(semua Kode_Uji sudah terisi EKF) → CSV fallback")
                    self._fallback_csv(label, duration, avg_vel, max_vel,
                                       bat_s, bat_e, bat_d, min_lidar,
                                       success, status)
                    return

                # batch_update: hanya kolom milik node.
                # C, D (pre-filled), O (manual), P–R & U (formula),
                # V (notes) TIDAK PERNAH disentuh.
                self.worksheet.batch_update([
                    {"range": f"A{row}:B{row}",
                     "values": [[label,
                                 datetime.now().strftime("%d/%m/%Y %H:%M")]]},
                    {"range": f"E{row}:H{row}",
                     "values": [[fb(bat_s), fb(bat_e), fb(bat_d),
                                 self.active_goal_name or self.active_goal_id or "N/A"]]},
                    {"range": f"I{row}:N{row}",
                     "values": [[round(self.ekf_distance, 4),
                                 round(duration, 3),
                                 self.replan_count,
                                 round(avg_vel, 4),
                                 round(max_vel, 4),
                                 min_lidar]]},
                    {"range": f"S{row}:T{row}",
                     "values": [[str(success).upper(), status]]},
                ], value_input_option="USER_ENTERED")

                self.get_logger().info(
                    f"Data terisi → baris {row} "
                    f"(attempt {attempt}/{MAX_WRITE_RETRY})")
                return

            except gspread.exceptions.APIError as e:
                self.get_logger().error(
                    f"Sheets API error (attempt {attempt}): {e}")
                if attempt < MAX_WRITE_RETRY:
                    time.sleep(2 ** attempt)
            except Exception as e:
                self.get_logger().error(
                    f"Gagal tulis Sheets (attempt {attempt}): {e}")
                if attempt < MAX_WRITE_RETRY:
                    time.sleep(2 ** attempt)

        self.get_logger().error(
            f"Semua {MAX_WRITE_RETRY} attempt gagal → CSV fallback")
        self._fallback_csv(label, duration, avg_vel, max_vel,
                           bat_s, bat_e, bat_d, min_lidar,
                           success, status)

    def _fallback_csv(self, label, duration, avg_vel, max_vel,
                      bat_s, bat_e, bat_d, min_lidar, success, status):
        path = os.path.expanduser(
            "~/tifav2_ws/logs/tifa_V1_fallback.csv")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        header = not os.path.exists(path)
        with open(path, "a") as f:
            if header:
                f.write("no,tanggal,bat_start,bat_end,bat_drop,goal_name,"
                        "ekf,waktu_sys,replan,avg_vel,max_vel,"
                        "min_lidar_front,success,status\n")
            f.write(f"{label},{datetime.now().strftime('%d/%m/%Y %H:%M')},"
                    f"{bat_s},{bat_e},{bat_d},"
                    f"{self.active_goal_name or self.active_goal_id or 'N/A'},"
                    f"{round(self.ekf_distance,4)},{round(duration,3)},"
                    f"{self.replan_count},{round(avg_vel,4)},"
                    f"{round(max_vel,4)},{min_lidar},{success},{status}\n")
        self.get_logger().warn(f"Fallback CSV: {path}")


# ══════════════════════════════════════════════════════════════
def main(args=None):
    rclpy.init(args=args)
    node = TifaGSheetLoggerV3()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node dihentikan.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()