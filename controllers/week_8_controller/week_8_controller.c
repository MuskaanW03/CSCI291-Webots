/*
 * week8_controller_v2.c  -  CSCI291 Webots Maze Project (e-puck)
 *
 * TASK: explore the maze without a stored map, measure the light at every dead
 * end (station), then drive the shortest known route to the brightest station
 * and stop there.
 *
 * ALGORITHM: LEFT-WALL FOLLOWER with PATH PRUNING.
 *   1. Exploration (explore): take any opening on the left; otherwise go
 *      straight; at a wall ahead turn right if there is an opening, else it is
 *      a dead end: measure the light and turn around.
 *   2. Route bookkeeping (route_add_run): every straight run is added to a
 *      route list as (absolute heading, length). A run in the opposite
 *      direction to the last entry cancels it (the robot is backing out of a
 *      detour), so the list is always the direct route from the start to the
 *      robot. A copy is saved at every dead end.
 *   3. The tour ends when a dead end is within START_RADIUS of the start
 *      (the robot is back in the start slot = the whole maze was visited).
 *   4. Final trip (go_to_best): square up in the start slot, then replay the
 *      saved route of the brightest station. Each piece is driven by distance;
 *      before turns the robot creeps up to a wall if needed, and the side
 *      opening of the last station is found with the side sensor and centred.
 *
 * DEVICES (extra, on the e-puck turretSlot):
 *   DistanceSensor "ds_front", "ds_left", "ds_right"  lookupTable [0 0 0, 0.3 0.3 0]
 *                  (value in metres, range 0.30 m; left/right rotated +/-90 deg)
 *   LightSensor    "light"  rotated to face UP (it must look at the lamp above)
 *   Position sensors and motors of the e-puck wheels (distance and turn angle).
 *   Total cost: 3 distance sensors + 1 light sensor.
 *
 * TEST_MODE below selects a single test or the full run (5).
 */

#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/distance_sensor.h>
#include <webots/light_sensor.h>
#include <stdio.h>
#include <math.h>
#include <string.h>

/* ===================== 1. SETTINGS ===================== */
#define TEST_MODE          5     
/* 1 = straight, 
2 = print sensors, 
3 = turn test, 
4 = one drive to the next event, 
5 = FULL RUN */

#define DEBUG_PRINTS       0     
/* 1 = also print the alignment, the pocket search
and the full move log (for debugging)           */

#define DRIVE_SPEED        6.0   /* rad/s straight (motor limit 6.28)         */
#define TURN_SPEED         2.0   /* rad/s turns                               */
#define DRIVE_CALIBRATION  1.0
#define TURN_CALIBRATION   1.122

// Distances in metres
#define FRONT_STOP    0.10   /* stop when a wall is this close ahead          */
#define LEFT_OPEN     0.25   /* left reading above this = opening on the left */
#define RIGHT_OPEN    0.28   /* right reading above this = opening on right
                                (must be BELOW the sensor range, see startup print) */
#define OPEN_CAP      0.30   /* widest opening we measure before centring     */
#define DEBOUNCE      2      /* consecutive steps a change must last          */
#define MAX_RUN       3.0    /* safety limit for one straight drive           */
#define START_RADIUS  0.40   /* dead end this close to the start = the start
                                (nearest real dead end is 0.59 m away)         */
#define MIN_SEG       0.15   /* route pieces shorter than this are dropped. Sits
                                between measurement leftovers (0.01-0.08 m) and
                                the shortest real piece (0.26 m)                */
#define ALIGN_SLACK   0.08   /* final trip: if a wall is within FRONT_STOP + this
                                after a stored distance, creep up to it         */
#define REPLAY_WINDOW 0.20   /* final trip, piece before the last: look for the side
                                opening this far either side of the stored distance */
#define SIDE_OPEN_REPLAY 0.25 /* right reading above this = opening (final trip)  */
#define POCKET_BIAS   0.04   /* final trip: stop this much short of the measured opening
                                centre (trim for the turn overshoot seen in testing);
                                set 0.0 to switch off */
#define ALIGN_DIST    0.15   /* final trip: back out this far in the start slot to
                                measure the robot's tilt against the slot walls */
#define ALIGN_MIN_DEG 0.5    /* tilt smaller than this is ignored (sensor resolution) */
#define ALIGN_MAX_DEG 6.0    /* tilt larger than this is not corrected (readings suspect) */
#define MAX_EVENTS    600    /* safety limit on decisions                     */
#define LIGHT_SAMPLES 4      /* readings averaged per direction at a dead end */
#define LIGHT_DIRS    1      /* 1 = measure once (light sensor faces UP). 4 = spin and
                                keep the best direction (only for a forward-facing sensor). */

/* ===================== FIXED E-PUCK CONSTANTS ===================== */
#define TIME_STEP      32
#define WHEEL_RADIUS   0.0205
#define AXLE_LENGTH    0.052
#define MAX_SPEED      6.28
#define POS_TOLERANCE  0.01
#define SETTLE_MS      100
#define PI             3.14159265358979
#define MAX_PATH       800
#define MAX_SEG        80
#define MAX_STATIONS   12

#define UNUSED __attribute__((unused))

/* ===================== GLOBAL STATE ===================== */
static WbDeviceTag left_motor, right_motor, left_encoder, right_encoder;
static WbDeviceTag ds_front, ds_left, ds_right, light;

static int    heading = 0;   // 0 = start direction, 1 = right, 2 = back, 3 = left 
static char   path_type[MAX_PATH];
static double path_value[MAX_PATH];
static int    path_len = 0;

// Direct route from the start to the robot: absolute heading + length 
static int    seg_h[MAX_SEG];
static double seg_len[MAX_SEG];
static int    n_seg = 0;

typedef struct {
  int    n;
  int    h[MAX_SEG];
  double len[MAX_SEG];
  double light;
} Station;

static Station stations[MAX_STATIONS];
static int n_stations = 0;

static int sim_over = 0;

typedef enum { EV_DIST, EV_FRONT, EV_LEFT_OPEN, EV_END } Ev;
static const char *ev_name[] UNUSED = { "max distance", "wall ahead", "left opening", "simulation ended" };

/* ===================== LOG ===================== */
static void log_move(char type, double value) {
  if (path_len < MAX_PATH) { path_type[path_len] = type; path_value[path_len] = value; path_len++; }
}

static void print_path(void) {
  printf("Move log (%d moves):\n  ", path_len);
  for (int i = 0; i < path_len; i++) {
    if (path_type[i] == 'F' || path_type[i] == 'B') printf("%c%.2f ", path_type[i], path_value[i]);
    else                                            printf("%c%.0f ", path_type[i], path_value[i]);
  }
  printf("\n");
}

/* ===================== 2. HARDWARE INIT ===================== */
static void init_robot(void) {
  wb_robot_init();

  left_motor    = wb_robot_get_device("left wheel motor");
  right_motor   = wb_robot_get_device("right wheel motor");
  left_encoder  = wb_robot_get_device("left wheel sensor");
  right_encoder = wb_robot_get_device("right wheel sensor");
  wb_position_sensor_enable(left_encoder, TIME_STEP);
  wb_position_sensor_enable(right_encoder, TIME_STEP);

  wb_motor_set_velocity(left_motor, DRIVE_SPEED);
  wb_motor_set_velocity(right_motor, DRIVE_SPEED);
  wb_motor_set_position(left_motor, 0.0);
  wb_motor_set_position(right_motor, 0.0);

  ds_front = wb_robot_get_device("ds_front");
  ds_left  = wb_robot_get_device("ds_left");
  ds_right = wb_robot_get_device("ds_right");
  light    = wb_robot_get_device("light");
  wb_distance_sensor_enable(ds_front, TIME_STEP);
  wb_distance_sensor_enable(ds_left,  TIME_STEP);
  wb_distance_sensor_enable(ds_right, TIME_STEP);
  wb_light_sensor_enable(light, TIME_STEP);

  wb_robot_step(TIME_STEP);   // sensors are NaN until the first step 
}

static void pause_ms(int ms) {
  int steps = ms / TIME_STEP + 1;
  for (int i = 0; i < steps; i++)
    if (wb_robot_step(TIME_STEP) == -1) { sim_over = 1; return; }
}

/* ===================== 3. LOW-LEVEL MOTION ===================== */
static int drive_wheels(double left_rad, double right_rad, double speed) {
  if (speed > MAX_SPEED) speed = MAX_SPEED;

  double left_target  = wb_position_sensor_get_value(left_encoder)  + left_rad;
  double right_target = wb_position_sensor_get_value(right_encoder) + right_rad;

  wb_motor_set_velocity(left_motor, speed);
  wb_motor_set_velocity(right_motor, speed);
  wb_motor_set_position(left_motor, left_target);
  wb_motor_set_position(right_motor, right_target);

  double dist = fmax(fabs(left_rad), fabs(right_rad));
  int max_steps = (int)((dist / speed) * 1000.0 / TIME_STEP * 2.0) + 50;

  for (int i = 0; i < max_steps; i++) {
    if (wb_robot_step(TIME_STEP) == -1) { sim_over = 1; return -1; }
    double err_l = fabs(left_target  - wb_position_sensor_get_value(left_encoder));
    double err_r = fabs(right_target - wb_position_sensor_get_value(right_encoder));
    if (err_l < POS_TOLERANCE && err_r < POS_TOLERANCE) return 0;
  }
  printf("WARNING: movement timed out (robot blocked?)\n");
  return -1;
}

static void stop_robot(void) {
  wb_motor_set_position(left_motor,  wb_position_sensor_get_value(left_encoder));
  wb_motor_set_position(right_motor, wb_position_sensor_get_value(right_encoder));
  pause_ms(SETTLE_MS);
}

/* ===================== 4. MOVEMENT PRIMITIVES ===================== */
static int UNUSED move_forward(double distance_m) {
  double rad = distance_m / WHEEL_RADIUS * DRIVE_CALIBRATION;
  int ok = drive_wheels(rad, rad, DRIVE_SPEED);
  log_move('F', distance_m);
  stop_robot();
  return ok;
}

static int move_backward(double distance_m) {
  double rad = distance_m / WHEEL_RADIUS * DRIVE_CALIBRATION;
  int ok = drive_wheels(-rad, -rad, DRIVE_SPEED);
  log_move('B', distance_m);
  stop_robot();
  return ok;
}

static int turn_left(double degrees) {
  double angle = degrees * PI / 180.0;
  double rad = (angle * AXLE_LENGTH / 2.0) / WHEEL_RADIUS * TURN_CALIBRATION;
  int ok = drive_wheels(-rad, rad, TURN_SPEED);
  heading = ((heading - (int)lround(degrees / 90.0)) % 4 + 4) % 4;
  log_move('L', degrees);
  stop_robot();
  return ok;
}

static int turn_right(double degrees) {
  double angle = degrees * PI / 180.0;
  double rad = (angle * AXLE_LENGTH / 2.0) / WHEEL_RADIUS * TURN_CALIBRATION;
  int ok = drive_wheels(rad, -rad, TURN_SPEED);
  heading = (heading + (int)lround(degrees / 90.0)) % 4;
  log_move('R', degrees);
  stop_robot();
  return ok;
}

static int turn_around(void) { return turn_left(180.0); }

// Turn on the spot to face absolute heading h (0..3) 
static void face(int h) {
  int d = ((h - heading) % 4 + 4) % 4;
  if (d == 1)      turn_right(90);
  else if (d == 2) turn_around();
  else if (d == 3) turn_left(90);
}

/* ===================== 5. SENSORS ===================== */
static double front_dist(void) { return wb_distance_sensor_get_value(ds_front); }
static double left_dist(void)  { return wb_distance_sensor_get_value(ds_left);  }
static double right_dist(void) { return wb_distance_sensor_get_value(ds_right); }
static int left_open(void)     { return left_dist() > LEFT_OPEN; }

static void UNUSED print_sensors(void) {
  printf("front=%.3f left=%.3f right=%.3f light=%.3f\n",
         front_dist(), left_dist(), right_dist(), wb_light_sensor_get_value(light));
}

/* Detects "wall seen, then opening". The side must first be seen as a wall
 * ("armed"), so an opening the robot already stands in is ignored. */
static int edge_detect(int is_open, int *armed, int *cnt) {
  if (*armed) {
    if (is_open) { if (++(*cnt) >= DEBOUNCE) return 1; }
    else *cnt = 0;
  } else {
    if (!is_open) { if (++(*cnt) >= DEBOUNCE) { *armed = 1; *cnt = 0; } }
    else *cnt = 0;
  }
  return 0;
}

/* ===================== 6. STRAIGHT DRIVING ===================== */
/*
 * Drive straight until: a wall is closer than FRONT_STOP (EV_FRONT),
 * max_dist is reached (EV_DIST), or - when watch_left is 1 - a wall on the
 * left turns into an opening (EV_LEFT_OPEN). *run gets the distance driven.
 * The robot is NOT stopped here for EV_LEFT_OPEN (centre_on_opening does it)
 * but the caller must stop it for the other results.
 */
static Ev drive_until(double max_dist, int watch_left, double *run) {
  double start_l = wb_position_sensor_get_value(left_encoder);
  double start_r = wb_position_sensor_get_value(right_encoder);
  double travelled = 0.0;
  int armed = !left_open(), cnt = 0;
  Ev ev = EV_DIST;

  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);

  while (1) {
    wb_motor_set_velocity(left_motor, DRIVE_SPEED);
    wb_motor_set_velocity(right_motor, DRIVE_SPEED);

    if (wb_robot_step(TIME_STEP) == -1) { sim_over = 1; ev = EV_END; break; }

    double ml = wb_position_sensor_get_value(left_encoder)  - start_l;
    double mr = wb_position_sensor_get_value(right_encoder) - start_r;
    travelled = (ml + mr) / 2.0 * WHEEL_RADIUS / DRIVE_CALIBRATION;

    if (front_dist() < FRONT_STOP) { ev = EV_FRONT; break; }
    if (travelled >= max_dist)     { ev = EV_DIST;  break; }
    if (watch_left && edge_detect(left_open(), &armed, &cnt)) { ev = EV_LEFT_OPEN; break; }
  }
  *run = travelled;
  return ev;
}

/*
 * Called while the robot is still moving at the near edge of a left opening.
 * Drives on until the far edge (or OPEN_CAP, or a wall ahead), then backs up
 * so the robot stands in the middle of the opening. Returns the extra
 * distance, measured from the detection point, at which it finally stands.
 */
 
static double centre_on_opening(void) {
  double start_l = wb_position_sensor_get_value(left_encoder);
  double start_r = wb_position_sensor_get_value(right_encoder);
  double s = 0.0, width = OPEN_CAP;
  int cnt = 0;

  while (1) {
    wb_motor_set_velocity(left_motor, DRIVE_SPEED);
    wb_motor_set_velocity(right_motor, DRIVE_SPEED);
    if (wb_robot_step(TIME_STEP) == -1) { sim_over = 1; return s; }

    double ml = wb_position_sensor_get_value(left_encoder)  - start_l;
    double mr = wb_position_sensor_get_value(right_encoder) - start_r;
    s = (ml + mr) / 2.0 * WHEEL_RADIUS / DRIVE_CALIBRATION;

    if (front_dist() < FRONT_STOP) break;
    if (!left_open()) { if (++cnt >= DEBOUNCE) { width = s; break; } } else cnt = 0;
    if (s >= OPEN_CAP) break;
  }
  stop_robot();

  double target = width / 2.0;
  if (target > s) target = s;
  if (s - target > 0.01) move_backward(s - target);
  return target;
}

/*
 * Final trip only. Drives one stored piece (length len) that ends at a
 * junction whose next turn is into a side opening (right_side = 1 for a right
 * turn, 0 for a left turn). Stored distances are only accurate to a few cm and
 * the opening is narrow, so instead of trusting len alone the robot drives to
 * REPLAY_WINDOW before it, watches that side for the wall -> opening change,
 * and centres on the opening, exactly as it did during the tour.
 * If no opening is seen it falls back to the stored distance.
 * Returns the distance the robot is now along the piece.
 */
 
static double find_side_opening(int right_side, double len) {
  double r1 = 0.0, pre = len - REPLAY_WINDOW;
  if (pre > 0.0) {
    Ev ev = drive_until(pre, 0, &r1);
    if (ev == EV_FRONT || ev == EV_END) { stop_robot(); return r1; }
  }

  double start_l = wb_position_sensor_get_value(left_encoder);
  double start_r = wb_position_sensor_get_value(right_encoder);
  double s = 0.0, s0 = 0.0, width = OPEN_CAP;
  int armed = 0, cnt = 0, found = 0;

  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);

  while (s < 2.0 * REPLAY_WINDOW) {
    wb_motor_set_velocity(left_motor, DRIVE_SPEED);
    wb_motor_set_velocity(right_motor, DRIVE_SPEED);
    if (wb_robot_step(TIME_STEP) == -1) { sim_over = 1; return r1 + s; }

    double ml = wb_position_sensor_get_value(left_encoder)  - start_l;
    double mr = wb_position_sensor_get_value(right_encoder) - start_r;
    s = (ml + mr) / 2.0 * WHEEL_RADIUS / DRIVE_CALIBRATION;

    if (front_dist() < FRONT_STOP) break;
    int open = right_side ? (right_dist() > SIDE_OPEN_REPLAY) : left_open();
    
    if (!found) {
      if (edge_detect(open, &armed, &cnt)) { found = 1; s0 = s; cnt = 0; }
    } 
    
    else {
      if (!open) { if (++cnt >= DEBOUNCE) { width = s - s0; break; } } else cnt = 0;
      if (s - s0 >= OPEN_CAP) { width = OPEN_CAP; break; }
    }
  }
  stop_robot();
#if DEBUG_PRINTS
  printf("  pocket search: found=%d, opening starts %.2f m, width %.2f m, centre %.2f m (stored piece %.2f m)\n",
         found, r1 + s0, width, r1 + s0 + width / 2.0, len);
#endif

  if (found) {                                   /* stand in the middle of the opening */
    double back = s - (s0 + width / 2.0) + POCKET_BIAS;
    if (back > 0.01) move_backward(back);
    return r1 + s0 + width / 2.0 - POCKET_BIAS;
  }
  double over = r1 + s - len;                    /* nothing seen: return to stored distance */
  if (over > 0.01) move_backward(over);
  return len;
}

/* ===================== 7. ROUTE (PATH PRUNING) ===================== */
/* Add a straight run. A run opposite to the last piece cancels it. */
static void route_add_run(int h, double r) {
  while (r > MIN_SEG && n_seg > 0 && seg_h[n_seg - 1] == (h + 2) % 4) {
    if (seg_len[n_seg - 1] > r) { seg_len[n_seg - 1] -= r; r = 0.0; }
    else                        { r -= seg_len[n_seg - 1]; n_seg--; }
  }
  if (r > MIN_SEG) {
    if (n_seg > 0 && seg_h[n_seg - 1] == h) seg_len[n_seg - 1] += r;
    else if (n_seg < MAX_SEG) { seg_h[n_seg] = h; seg_len[n_seg] = r; n_seg++; }
  }
  if (n_seg > 0 && seg_len[n_seg - 1] < MIN_SEG) n_seg--;
}

static double route_total(void) {
  double t = 0.0;
  for (int i = 0; i < n_seg; i++) t += seg_len[i];
  return t;
}

/* ===================== 8. STATIONS (LIGHT) ===================== */
static void UNUSED record_station(void) {
  // The light sensor faces up, so one averaged reading is enough

  pause_ms(100);
  double best = 0.0, reading[4] = { 0.0, 0.0, 0.0, 0.0 };
  
  for (int a = 0; a < LIGHT_DIRS; a++) {
    double sum = 0.0;
    
    for (int i = 0; i < LIGHT_SAMPLES; i++) {
      wb_robot_step(TIME_STEP);
      sum += wb_light_sensor_get_value(light);
    }
    
    reading[a] = sum / LIGHT_SAMPLES;
    if (a == 0 || reading[a] > best) best = reading[a];
    if (LIGHT_DIRS > 1) turn_left(90);
  }
  printf("  light readings:");
  
  for (int a = 0; a < LIGHT_DIRS; a++) printf(" %.3f", reading[a]);
  printf("\n");
  
  if (n_stations >= MAX_STATIONS) { printf("WARNING: too many stations\n"); return; }
  Station *s = &stations[n_stations];
  s->light = best;
  s->n = n_seg;
  memcpy(s->h, seg_h, sizeof(int) * n_seg);
  memcpy(s->len, seg_len, sizeof(double) * n_seg);
  printf("STATION %d: light = %.3f (direct route: %d pieces, %.2f m)\n",
         n_stations, s->light, s->n, route_total());
  n_stations++;
}

/* Print the stored direct route to every station. The letters assume the
 * robot starts facing east (heading 0) */
static void UNUSED print_routes(void) {
  static const char *dir[4] = { "E", "S", "W", "N" };
  for (int k = 0; k < n_stations; k++) {
    printf("Station %d (light %.3f): ", k, stations[k].light);
    for (int i = 0; i < stations[k].n; i++)
      printf("%s%.2f ", dir[stations[k].h[i]], stations[k].len[i]);
    printf("\n");
  }
}

/* ===================== 9. EXPLORATION (LEFT-WALL RULE) ===================== */
static void UNUSED explore(void) {
  for (int n = 0; n < MAX_EVENTS && !sim_over; n++) {
    double run = 0.0;
    Ev ev = drive_until(MAX_RUN, 1, &run);
    if (ev == EV_END) return;

    if (ev == EV_LEFT_OPEN) {                 /* rule 1: take the left opening */
      run += centre_on_opening();
      log_move('F', run);
      route_add_run(heading, run);
      printf("run %.2f m: opening on the left -> turn LEFT\n", run);
      turn_left(90);
      continue;
    }

    stop_robot();
    log_move('F', run);
    route_add_run(heading, run);

    if (ev == EV_DIST) { printf("run %.2f m: no wall found, keep going\n", run); continue; }

    /* wall ahead */
    if (left_dist() > LEFT_OPEN) {
      printf("run %.2f m: wall ahead, left free -> turn LEFT\n", run);
      turn_left(90);
    } else if (right_dist() > RIGHT_OPEN) {
      printf("run %.2f m: wall ahead, right free -> turn RIGHT\n", run);
      turn_right(90);
    } else {                                  /* dead end */
      printf("  dead end: net distance from start = %.2f m\n", route_total());
      if (route_total() < START_RADIUS) {
        printf("Back at the start: whole maze explored.\n");
        return;
      }
      printf("run %.2f m: DEAD END\n", run);
      record_station();
      turn_around();
    }
  }
  printf("WARNING: event limit reached\n");
}

/* ===================== 10. GO TO THE BRIGHTEST STATION ===================== */
/*
 * Final trip only. Called while the robot is still in the start slot, facing the
 * end wall. The slot has two parallel side walls, so if the robot is turned by an
 * angle phi (counter-clockwise positive) from the slot axis, backing out by d
 * changes the left distance by +d*sin(phi) and the right distance by -d*sin(phi).
 * The robot backs out ALIGN_DIST, averages both sides to estimate phi, turns by
 * -phi, and drives back to where it was, so the stored first piece still fits.
 */
static void align_in_slot(void) {
  double dl1 = left_dist(), dr1 = right_dist();
  if (dl1 > LEFT_OPEN || dr1 > LEFT_OPEN) return;      /* not between two walls: skip */

  move_backward(ALIGN_DIST);
  double dl2 = left_dist(), dr2 = right_dist();
  if (dl2 > LEFT_OPEN || dr2 > LEFT_OPEN) {            /* left the slot walls: undo and skip */
    move_forward(ALIGN_DIST);
    return;
  }

  double phi = ((dl2 - dl1) + (dr1 - dr2)) / (2.0 * ALIGN_DIST);   /* rad, CCW positive */
  double deg = phi * 180.0 / PI;
#if DEBUG_PRINTS
  printf("  start-slot alignment: robot is turned %+.1f deg from the slot axis\n", deg);
#endif

  if (fabs(deg) >= ALIGN_MIN_DEG && fabs(deg) <= ALIGN_MAX_DEG) {
    if (deg > 0) turn_right(deg);
    else         turn_left(-deg);
  }
  move_forward(ALIGN_DIST);                            /* back to the dead end */
}

static void UNUSED go_to_best(void) {
  if (n_stations == 0) { printf("No stations found.\n"); return; }

  int best = 0;
  for (int i = 1; i < n_stations; i++)
    if (stations[i].light > stations[best].light) best = i;
  Station *b = &stations[best];
  printf("BRIGHTEST: station %d (light = %.3f), route of %d pieces\n", best, b->light, b->n);

  align_in_slot();                 /* square up in the start slot before turning around */

  for (int i = 0; i < b->n; i++) {
    int last = (i == b->n - 1);
    double run = 0.0;
    face(b->h[i]);

    /* Piece before the last: the next turn goes into the station's narrow
     * opening, so find that opening with the side sensor and centre on it. */
    int turn = last ? 0 : ((b->h[i + 1] - b->h[i]) % 4 + 4) % 4;   /* 1 = right, 3 = left */
    if (i == b->n - 2 && (turn == 1 || turn == 3) && b->len[i] > 0.10) {
      run = find_side_opening(turn == 1, b->len[i]);
      log_move('F', run);
      continue;
    }

    Ev ev = drive_until(last ? b->len[i] + 0.30 : b->len[i], 0, &run);  /* last piece: creep to the end wall */
    stop_robot();

    /* Stored distances are only accurate to a few cm. If the piece ended on its
     * distance (not on a wall) but a wall is just ahead, creep up to the same
     * stopping distance the tour used, so the next turn is made in the same
     * place instead of a few cm early (which clipped a wall corner). */
    if (!last && ev == EV_DIST) {
      double f = front_dist();
      if (f > FRONT_STOP && f < FRONT_STOP + ALIGN_SLACK) {
        double extra = 0.0;
        drive_until(ALIGN_SLACK + 0.02, 0, &extra);
        stop_robot();
        run += extra;
      }
    }
    log_move('F', run);
  }
  printf("STOPPED at the brightest station.\n");
}

/* ===================== 11. TESTS / FULL RUN ===================== */
#if TEST_MODE == 1
static void run_selected(void) { move_forward(0.30); }
#elif TEST_MODE == 2
static void run_selected(void) {
  for (int i = 0; i < 150; i++) { wb_robot_step(TIME_STEP); if (i % 10 == 0) print_sensors(); }
}
#elif TEST_MODE == 3
static void run_selected(void) {
  for (int i = 1; i <= 4; i++) { printf("Left turn %d of 4\n", i); turn_left(90); }
}
#elif TEST_MODE == 4
static void run_selected(void) {
  double run = 0.0;
  Ev ev = drive_until(MAX_RUN, 1, &run);
  if (ev == EV_LEFT_OPEN) run += centre_on_opening(); else stop_robot();
  printf("Event: %s, run = %.3f m\n", ev_name[ev], run);
  print_sensors();
}
#else
static void run_selected(void) {
  explore();                     /* visit every dead end, measure light */
  print_routes();                /* show the stored route to each station */
  if (!sim_over) go_to_best();   /* direct route to the brightest one */
}
#endif

/* ===================== MAIN ===================== */
int main(void) {
  init_robot();
  printf("Controller started (TEST_MODE = %d)\n", TEST_MODE);
  printf("Distance sensor range: front %.2f  left %.2f  right %.2f m (right must exceed %.2f)\n",
         wb_distance_sensor_get_max_value(ds_front), wb_distance_sensor_get_max_value(ds_left),
         wb_distance_sensor_get_max_value(ds_right), RIGHT_OPEN);
  pause_ms(500);

  run_selected();

#if DEBUG_PRINTS
  print_path();
#endif
  printf("Total simulated time: %.1f s\n", wb_robot_get_time());
  printf("Finished.\n");
  while (wb_robot_step(TIME_STEP) != -1) { }
  wb_robot_cleanup();
  return 0;
}