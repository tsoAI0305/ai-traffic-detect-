# Integrated Autonomous Simulation — strict stop v5 (fixed)
# - Fixes to avoid forcing vehicles to stop after they've passed the stop line
# - Ensure stop_lock only engages when the stop line is ahead (incoming_dist > 0)
# - Clean, consistent release of stop_lock when vehicle has passed the stop line or green light
# - Minimal conservative changes; kept original behavior otherwise

import pygame
import math
import random
import traceback
from typing import List

# --- constants ---
GAME_WIDTH, UI_WIDTH = 500, 250
WIDTH, HEIGHT = GAME_WIDTH + UI_WIDTH, 600
CAR_SIZE, FPS = (40, 80), 60

LANE_WIDTH = 80
NUM_LANES = 3
ROAD_WIDTH = LANE_WIDTH * NUM_LANES
ROAD_X = (GAME_WIDTH - ROAD_WIDTH) // 2
LANE_CENTERS = [ROAD_X + i * LANE_WIDTH + LANE_WIDTH // 2 for i in range(NUM_LANES)]

RADAR_ANGLES = [0, 45, 90, 135, 180, 225, 270, 315]
_RADAR_SIN_COS = [(math.cos(math.radians(90 + a)), -math.sin(math.radians(90 + a))) for a in RADAR_ANGLES]

WHITE, BLACK = (255, 255, 255), (20, 20, 20)
RED, GREEN, YELLOW, ORANGE = (255, 0, 0), (0, 255, 0), (255, 255, 0), (255, 165, 0)
DARK_RED, DARK_GREEN, DARK_YELLOW = (60, 0, 0), (0, 60, 0), (60, 60, 0)
GRAY, UI_BG = (100, 100, 100), (30, 30, 40)

DEBUG = False

# lights / influence
LIGHT_SPAWN_DIST = 3000
LIGHT_INFLUENCE_BASE = 600
LIGHT_INFLUENCE_SPEED_FACTOR = 60
FORCE_STOP_DIST = 8

# tuning
SEARCH_BASE = 1500
SEARCH_SPEED_FACTOR = 180
RED_HARD_NO_LC = 140
RED_SOFT_NO_LC = 360
MIN_SPEED_ALLOW_LC = 3.0

SCORE_DIFF_REQ = 16
BASE_SIDE_REQ = 85
BASE_SIDE_REQ_LB = 70

BRAKE_RATE = 3.2
EMERGENCY_MULT = 2.0

NPC_LC_COOLDOWN = (60, 200)
NPC_LC_COOLDOWN_AFTER = 90

INTENT_Y_RADIUS = 160
INTENT_MIN_DELAY = 3
INTENT_MAX_DELAY = 10

OPPORTUNISTIC_COMMIT_SIDE = 120
OPPORTUNISTIC_DIFF_INTENT = 8
OPPORTUNISTIC_MIN_SIDE_INTENT = 60
OPPORTUNISTIC_INTENT_DELAY = (3, 10)

SIDE_SOLO_THRESHOLD = 110
SOLO_LANE_CHECK_INTERVAL = (2 * FPS, 4 * FPS)

PROJ_SECONDS = 0.9
PROJ_FRAMES = max(1, int(PROJ_SECONDS * FPS))
FORWARD_CLEARANCE_PX = 150

# warmup
WARMUP_FRAMES = 2 * FPS

# queue stop thresholds
STOP_SPEED_THRESHOLD = 0.6
STOP_DIST_THRESHOLD = 80
STOP_SPEED_FOR_LEAD = 0.5
LEAD_QUEUE_DIST = 300

# safe removal
NPC_REMOVE_BOTTOM = HEIGHT + 800
NPC_REMOVE_TOP = -2000

# minimum stop lock frames to avoid micro-movements
MIN_STOP_LOCK_FRAMES = 12

# id
_global_npc_id = 1
def next_npc_id():
    global _global_npc_id
    nid = _global_npc_id; _global_npc_id += 1; return nid

# helpers
def cast_radars_at(pos: pygame.math.Vector2, walls: List[pygame.Rect], obstacles):
    radars=[]
    for dx_unit, dy_unit in _RADAR_SIN_COS:
        length=0; x,y=float(pos.x), float(pos.y)
        while length<200:
            x+=dx_unit*5; y+=dy_unit*5; length+=5
            p=pygame.Rect(x-2,y-2,4,4)
            hit=any(w.colliderect(p) for w in walls)
            if not hit:
                for o in obstacles:
                    if getattr(o,'rect',None) is None: continue
                    if o.rect.colliderect(p): hit=True; break
            if hit: break
        radars.append(((x,y),int(length)))
    return radars

def is_target_lane_clear(caller_x, caller_y, target_lane_x, obstacles, player_world_speed, proj_frames=PROJ_FRAMES, forward_px=FORWARD_CLEARANCE_PX):
    for o in obstacles:
        ox = getattr(o,'pos_x',None); oy = getattr(o,'pos_y',None)
        if ox is None:
            ox = o.position.x; oy = o.position.y
        if abs(ox - target_lane_x) < (LANE_WIDTH * 0.55):
            obj_speed = getattr(o,'speed',0)
            future_y = oy + proj_frames * (player_world_speed - obj_speed)
            if future_y < caller_y + forward_px: return False
    return True

def is_lane_reserved(target_lane_idx, caller_y, vehicles, y_radius=INTENT_Y_RADIUS):
    if target_lane_idx is None: return False
    for v in vehicles:
        intent = getattr(v,'intent_lane', None)
        if intent == target_lane_idx and getattr(v,'intent_timer',0) > 0:
            vy = getattr(v,'pos_y', None)
            if vy is None: vy = v.position.y
            if abs(vy - caller_y) < y_radius: return True
    return False

def will_cross_stop(curr_speed, dist_to_stop, brake_rate=BRAKE_RATE, safety_margin=6, emergency_mult=EMERGENCY_MULT):
    s = curr_speed; total=0.0; steps=0
    while s>0 and steps<500:
        total += s; s = max(0.0, s - brake_rate * emergency_mult); steps+=1
    return total > max(0.0, dist_to_stop - safety_margin)

def is_stopped_vehicle_in_lane(target_lane_x, caller_y, obstacles, y_radius=160, speed_thresh=0.6):
    for o in obstacles:
        ox = getattr(o,'pos_x',None); oy = getattr(o,'pos_y',None)
        if ox is None:
            ox = o.position.x; oy = o.position.y
        if abs(ox - target_lane_x) < (LANE_WIDTH * 0.55):
            if abs(oy - caller_y) < y_radius and getattr(o,'speed',0) < speed_thresh:
                return True
    return False

# TrafficLight
class TrafficLight:
    def __init__(self,y):
        self.x = ROAD_X - 50; self.y = y
        self.state = random.choices(["GREEN","YELLOW","RED"], weights=[0.6,0.2,0.2])[0]
        self.durations = {"GREEN":200,"YELLOW":100,"RED":450}
        if self.state=="RED": self.timer = random.randint(0, max(0,int(self.durations["RED"]*0.25)))
        else: self.timer = random.randint(0, max(0,self.durations[self.state]-1))
        self.stop_line_y = y + 120
    def update(self, player_speed):
        self.y += player_speed; self.stop_line_y += player_speed; self.timer += 1
        if self.timer >= self.durations[self.state]:
            self.timer = 0; cycle=["GREEN","YELLOW","RED"]; self.state = cycle[(cycle.index(self.state)+1)%3]
    def draw(self, screen):
        pygame.draw.line(screen, WHITE, (ROAD_X,self.stop_line_y),(ROAD_X+ROAD_WIDTH,self.stop_line_y),5)
        box = pygame.Rect(self.x,self.y,40,100); pygame.draw.rect(screen,(30,30,30),box,border_radius=5)
        pygame.draw.circle(screen, RED if self.state=="RED" else DARK_RED, (self.x+10,self.y+20),10)
        pygame.draw.circle(screen, YELLOW if self.state=="YELLOW" else DARK_YELLOW, (self.x+10,self.y+50),10)
        pygame.draw.circle(screen, GREEN if self.state=="GREEN" else DARK_GREEN, (self.x+10,self.y+80),10)

# Player Car
class Car:
    def __init__(self,x,y):
        self.original_image = pygame.Surface(CAR_SIZE, pygame.SRCALPHA)
        pygame.draw.rect(self.original_image, GREEN, (0,0,CAR_SIZE[0],CAR_SIZE[1]), border_radius=6)
        pygame.draw.rect(self.original_image, YELLOW, (5,0,12,6))
        self.image = self.original_image
        self.rect = self.image.get_rect(center=(x,y))
        self.mask = pygame.mask.from_surface(self.image)
        self.position = pygame.math.Vector2(x,y)
        self.angle = 0; self.speed = 0.0; self.max_speed = 15.0
        self.radars = []; self.alive=True; self.distance_traveled=0.0
        self.auto_mode=True; self.target_lane=1
        self.lane_change_cd = random.randint(NPC_LC_COOLDOWN[0], NPC_LC_COOLDOWN[1])
        self.blinker = 0
        self.incoming_light = None; self.incoming_dist = None
        self.intent_lane = None; self.intent_timer = 0
        self.opportunistic_timer = random.randint(3*FPS, 5*FPS)
        self.age_frames = 0
        self.stop_lock = False; self.stop_lock_timer = 0; self.resume_timer = 0
        self.passed_stop = False
        # debug
        self.debug_best_score=0; self.debug_benefit=0; self.debug_proj_clear=False
        self.debug_reserved=False; self.debug_blocked=False; self.debug_front_blocked=False

    def ai_control(self, npcs, walls):
        if not self.alive or len(self.radars) < 8: return
        f, fl, l, lb, b, rb, r, fr = [self.radars[i][1] for i in range(8)]
        light_influence = LIGHT_INFLUENCE_BASE + int(self.speed * LIGHT_INFLUENCE_SPEED_FACTOR)
        target_v = self.max_speed
        allow_lane_change = True

        # If we have a nearby traffic light that is relevant, handle it.
        if self.incoming_light and self.incoming_dist is not None and self.incoming_dist < light_influence:
            dist_to_stop = self.incoming_dist
            # Only engage stop logic if the stop-line is ahead (dist_to_stop > 0)
            if self.incoming_light.state in ["RED","YELLOW"]:
                target_v_from_light = max(0, (dist_to_stop - 20)/10)
                target_v = min(target_v, target_v_from_light)
                if dist_to_stop > 0 and not self.passed_stop:
                    if will_cross_stop(self.speed, dist_to_stop) or dist_to_stop < STOP_DIST_THRESHOLD:
                        self.stop_lock = True
                        self.stop_lock_timer = max(getattr(self,'stop_lock_timer',0), MIN_STOP_LOCK_FRAMES)
                        self.speed = 0.0
                        allow_lane_change=False; self.blinker=0
                        self.lane_change_cd = max(self.lane_change_cd, 3*FPS)
                        self.opportunistic_timer = 6*FPS
                        if dist_to_stop < FORCE_STOP_DIST: self.speed = 0.0
            elif self.incoming_light.state == "GREEN":
                # release stop_lock if we've passed the stop or timer expired
                if self.stop_lock and (self.passed_stop or getattr(self,'stop_lock_timer',0) <= 0):
                    self.stop_lock=False
                    self.resume_timer = random.randint(0,6)
                    # re-enable opportunistic shortly after resume
                    self.opportunistic_timer = min(self.opportunistic_timer, FPS//3)
                    self.lane_change_cd = min(self.lane_change_cd, 12)
                if self.speed <= 0.1 and dist_to_stop is not None and dist_to_stop < 14 and self.resume_timer == 0:
                    self.speed = min(self.max_speed, 1.0)

        # Decrement stop_lock_timer
        if getattr(self,'stop_lock_timer',0) > 0:
            self.stop_lock_timer = max(0, self.stop_lock_timer - 1)

        # If we've passed the stop line, ensure stop_lock is cleared (defensive)
        if getattr(self,'incoming_dist', None) is not None:
            self.passed_stop = (self.incoming_dist <= 0)
            if self.passed_stop and self.stop_lock:
                # Clear stale stop locks when the vehicle has passed the stop line.
                self.stop_lock = False
                self.stop_lock_timer = 0
                self.resume_timer = 0
                self.opportunistic_timer = min(self.opportunistic_timer, FPS//3)
                self.lane_change_cd = min(self.lane_change_cd, 12)

        # Enforce stop_lock: if engaged, force stop and skip speed/maneuver updates
        if getattr(self,'stop_lock', False):
            self.speed = 0.0
            return

        # ordinary opportunistic / lane-change logic (unchanged except stopped-lane checks)
        self.age_frames += 1
        self.lane_change_cd = max(0, self.lane_change_cd - 1)
        if not self.stop_lock and self.age_frames > WARMUP_FRAMES:
            self.opportunistic_timer -= 1
            if self.opportunistic_timer <= 0 and self.lane_change_cd == 0:
                candidate_map = {-1: fl, 0: f, 1: fr}
                best_delta = 0; best_score = candidate_map[0]
                for d in (-1,1):
                    cand_lane = self.target_lane + d
                    if 0 <= cand_lane < NUM_LANES:
                        sc = candidate_map[d]
                        if sc > best_score:
                            best_score = sc; best_delta = d
                self.debug_best_score = best_score; self.debug_benefit = best_score - f
                if best_delta != 0:
                    lane_idx = self.target_lane + best_delta; lane_x = LANE_CENTERS[lane_idx]
                    obstacles = list(npcs)
                    if is_stopped_vehicle_in_lane(lane_x, self.position.y, obstacles, y_radius=160, speed_thresh=0.6):
                        self.opportunistic_timer = random.randint(*SOLO_LANE_CHECK_INTERVAL)
                    else:
                        proj_clear = is_target_lane_clear(self.position.x, self.position.y, lane_x, obstacles, player_world_speed=self.speed)
                        reserved = is_lane_reserved(lane_idx, self.position.y, [self] + obstacles)
                        blocked = any(abs(n.rect.centerx - lane_x) < 40 and n.rect.centery < self.rect.centery + 140 for n in npcs)
                        if not reserved and proj_clear and not blocked:
                            blinker_dir = -1 if lane_idx < self.target_lane else 1
                            self.target_lane = lane_idx; self.lane_change_cd = 120; self.opportunistic_timer = 5*FPS; self.blinker = blinker_dir
                else:
                    self.opportunistic_timer = random.randint(*SOLO_LANE_CHECK_INTERVAL)

        # resume handling
        if getattr(self,'resume_timer',0) > 0:
            self.resume_timer -= 1
            self.speed = 0.0
            return

        # forward obstacle effect and speed smoothing
        safe_gap = 100 + (self.speed * 6)
        obs_v = self.max_speed
        if f < 65: obs_v = 0 if f < 50 else 4.0
        elif f < safe_gap: obs_v = 5.0
        target_v = min(self.max_speed, obs_v, target_v)
        if self.speed < target_v: self.speed = min(self.speed + 0.18, target_v)
        else: self.speed = max(self.speed - BRAKE_RATE, target_v)

        # intent timer handling
        if getattr(self,'intent_timer',0) > 0:
            self.intent_timer = max(0, self.intent_timer - 1)
            if self.intent_timer == 0:
                intent_lane_idx = getattr(self,'intent_lane', None)
                if intent_lane_idx is not None:
                    lane_x = LANE_CENTERS[int(intent_lane_idx)]
                    obstacles = list(npcs)
                    if is_stopped_vehicle_in_lane(lane_x, self.position.y, obstacles, y_radius=160, speed_thresh=0.6):
                        self.intent_lane=None; self.intent_timer=0
                    else:
                        proj_clear = is_target_lane_clear(self.position.x, self.position.y, lane_x, obstacles, player_world_speed=self.speed)
                        blocked = any(abs(n.rect.centerx - lane_x) < 40 and n.rect.centery < self.rect.centery + 140 for n in npcs)
                        reserved = is_lane_reserved(intent_lane_idx, self.position.y, [self] + obstacles)
                        if proj_clear and not blocked and not reserved:
                            blinker_dir = -1 if intent_lane_idx < self.target_lane else 1
                            self.target_lane = intent_lane_idx; self.lane_change_cd = 120; self.opportunistic_timer = 5*FPS; self.blinker = blinker_dir
                        self.intent_lane=None; self.intent_timer=0

        # lateral control
        target_lane_x = LANE_CENTERS[self.target_lane]; dx = target_lane_x - self.position.x
        if abs(dx) < 1.0: self.blinker = 0
        if abs(dx) > 0.5:
            lat_v = max(-3.0, min(3.0, dx * 0.12)); self.position.x += lat_v; self.angle = -6 * (lat_v/3.0); self.blinker = 1 if dx>0 else -1
        else:
            self.angle = 0; self.position.x = target_lane_x

    def handle_input(self, npcs, walls):
        if not self.alive: return
        if self.auto_mode: self.ai_control(npcs, walls); return
        keys = pygame.key.get_pressed()
        if keys[pygame.K_LEFT]: self.position.x -= 6; self.angle = 5
        elif keys[pygame.K_RIGHT]: self.position.x += 6; self.angle = -5
        else: self.angle = 0
        if keys[pygame.K_UP]: self.speed = min(self.speed + 0.2, self.max_speed)
        elif keys[pygame.K_DOWN]: self.speed = max(self.speed - 0.5, 0)

    def update(self, walls, npcs, traffic_lights):
        self.image = pygame.transform.rotate(self.original_image, self.angle)
        self.rect = self.image.get_rect(center=self.position)
        self.mask = pygame.mask.from_surface(self.image)
        self.check_collision(walls, npcs)
        dynamic_search = SEARCH_BASE + int(self.speed * SEARCH_SPEED_FACTOR)

        # Find the closest traffic light stop line (distance from car front/top to stop line)
        nearest = None
        nearest_dist = None
        for lt in traffic_lights:
            dist = lt.stop_line_y - self.rect.top  # positive if stop line is ahead (below top)
            if nearest is None or dist < nearest_dist:
                nearest = lt; nearest_dist = dist

        # Determine incoming_light and incoming_dist conservatively:
        # - incoming_dist is set only when the stop line is reasonably near (within dynamic_search)
        # - we also set passed_stop based on the nearest stop line (dist <= 0 means we've passed it)
        if nearest is not None:
            # compute and store the raw distance (could be negative if we've passed it)
            raw_dist = nearest_dist
            # only treat as incoming if within dynamic_search AND not far behind (we allow small negative to register pass)
            if raw_dist is not None and -CAR_SIZE[1] < raw_dist < dynamic_search:
                self.incoming_light = nearest
                self.incoming_dist = raw_dist
            else:
                self.incoming_light = None
                self.incoming_dist = None
            # set passed_stop based on the relative position to the nearest stop line
            self.passed_stop = (raw_dist is not None and raw_dist <= 0)
            # Clear stale stop_lock if we've passed the nearest stop line
            if self.passed_stop and self.stop_lock:
                self.stop_lock = False
                self.stop_lock_timer = 0
                self.resume_timer = 0
                self.opportunistic_timer = min(self.opportunistic_timer, FPS//3)
                self.lane_change_cd = min(self.lane_change_cd, 12)
        else:
            self.incoming_light = None
            self.incoming_dist = None
            self.passed_stop = False

        obstacles = list(npcs)
        self.radars = cast_radars_at(self.position, walls, obstacles)
        if self.alive: self.distance_traveled += self.speed

    def check_collision(self, walls, npcs):
        if self.position.x < ROAD_X + 20 or self.position.x > ROAD_X + ROAD_WIDTH - 20:
            self.alive = False; return
        for npc in npcs:
            if self.mask.overlap(npc.mask, (npc.rect.x - self.rect.x, npc.rect.y - self.rect.y)):
                self.alive = False; break

    def draw(self, screen, show_radar):
        screen.blit(self.image, self.rect)
        if getattr(self,'intent_lane',None) is not None and getattr(self,'intent_timer',0) > 0:
            pygame.draw.polygon(screen, (255,200,0), [(self.rect.centerx,self.rect.top-8),(self.rect.centerx-6,self.rect.top+2),(self.rect.centerx+6,self.rect.top+2)])
        if self.blinker != 0 and (pygame.time.get_ticks()//300) % 2 == 0:
            bx = self.rect.left if self.blinker == -1 else self.rect.right-8
            pygame.draw.rect(screen, ORANGE, (bx, self.rect.top+5,8,8)); pygame.draw.rect(screen, ORANGE, (bx, self.rect.bottom-13,8,8))
        if not self.alive:
            ov = pygame.Surface(self.rect.size, pygame.SRCALPHA); ov.fill((255,0,0,130)); screen.blit(ov, self.rect)
        if show_radar:
            for r in self.radars:
                c = RED if r[1] < 60 else (YELLOW if r[1] < 120 else GREEN)
                pygame.draw.line(screen, c, self.position, r[0], 1)

# NPC_Car (same structure, with passed_stop logic)
class NPC_Car:
    def __init__(self, lane, y):
        self.id = next_npc_id()
        self.lane = lane
        self.target_x = float(LANE_CENTERS[lane])
        self.pos_x, self.pos_y = self.target_x, float(y)
        self.rect = pygame.Rect(0,0,CAR_SIZE[0],CAR_SIZE[1]); self.rect.center=(self.pos_x,self.pos_y)
        self.speed = random.uniform(7,12); self.max_speed = self.speed
        self.color = (random.randint(100,200), random.randint(100,255), 255)
        self.image = pygame.Surface(CAR_SIZE); self.image.fill(self.color)
        self.mask = pygame.mask.from_surface(self.image)
        self.lane_change_cd = random.randint(NPC_LC_COOLDOWN[0], NPC_LC_COOLDOWN[1])
        self.blinker = 0
        self.intent_lane = None; self.intent_timer = 0
        self.opportunistic_timer = random.randint(3*FPS, 5*FPS)
        self.age_frames = 0; self.radars = []
        self.stop_lock = False; self.stop_lock_timer = 0; self.resume_timer = 0
        self.passed_stop = False
        # debug
        self.debug_target_v=0.0; self.debug_desired_gap=0.0; self.debug_lead_id=None
        self.debug_best_score=0; self.debug_benefit=0; self.debug_proj_clear=False; self.debug_reserved=False; self.debug_blocked=False; self.debug_front_blocked=False

    def update(self, player_speed, npcs, player_car, traffic_lights, walls):
        self.age_frames += 1
        dynamic_search = SEARCH_BASE + int(self.speed * SEARCH_SPEED_FACTOR)

        # Find nearest traffic light relative to the front of the NPC (pos_y - half height)
        nearest = None; nearest_dist = None
        front_y = self.pos_y - CAR_SIZE[1] / 2
        for lt in traffic_lights:
            dist = lt.stop_line_y - front_y
            if nearest is None or dist < nearest_dist:
                nearest = lt; nearest_dist = dist

        # Update incoming_light/incoming_dist/passed_stop similar to Player Car
        if nearest is not None:
            raw_dist = nearest_dist
            if raw_dist is not None and -CAR_SIZE[1] < raw_dist < dynamic_search:
                self.incoming_light = nearest
                self.incoming_dist = raw_dist
            else:
                self.incoming_light = None
                self.incoming_dist = None
            self.passed_stop = (raw_dist is not None and raw_dist <= 0)
            if self.passed_stop and self.stop_lock:
                self.stop_lock=False; self.stop_lock_timer=0; self.resume_timer=0
                self.opportunistic_timer = min(self.opportunistic_timer, FPS//3)
                self.lane_change_cd = min(self.lane_change_cd, 12)
        else:
            self.incoming_light = None; self.incoming_dist = None; self.passed_stop = False

        # strict stop lock only if incoming_dist exists, >0 and not passed_stop (guarded)
        if self.incoming_light and self.incoming_dist is not None:
            light_influence = LIGHT_INFLUENCE_BASE + int(self.speed * LIGHT_INFLUENCE_SPEED_FACTOR)
            if self.incoming_light.state in ["RED","YELLOW"] and self.incoming_dist < light_influence:
                # only engage if stop line is ahead (incoming_dist > 0) and we would cross it
                if self.incoming_dist > 0 and not self.passed_stop:
                    if will_cross_stop(self.speed, self.incoming_dist) or self.incoming_dist < RED_HARD_NO_LC or self.speed < STOP_SPEED_THRESHOLD:
                        self.stop_lock = True
                        self.stop_lock_timer = max(getattr(self,'stop_lock_timer',0), MIN_STOP_LOCK_FRAMES)
                        self.speed = 0.0
                        self.lane_change_cd = max(self.lane_change_cd, 3*FPS)
                        self.opportunistic_timer = 6*FPS
            elif self.incoming_light.state == "GREEN":
                if self.stop_lock and getattr(self,'stop_lock_timer',0) <= 0:
                    self.stop_lock = False
                    self.resume_timer = random.randint(0,6)
                    self.opportunistic_timer = min(self.opportunistic_timer, FPS//3)
                    self.lane_change_cd = min(self.lane_change_cd, 12)
                if self.speed <= 0.1 and self.incoming_dist is not None and self.incoming_dist < 14 and self.resume_timer == 0:
                    self.speed = min(self.max_speed, 1.0)

        # decrement stop_lock_timer
        if getattr(self,'stop_lock_timer',0) > 0:
            self.stop_lock_timer = max(0, self.stop_lock_timer - 1)

        # obstacles & radars
        obstacles = [player_car] + [n for n in npcs if n != self]
        pos = pygame.math.Vector2(self.pos_x, self.pos_y)
        self.radars = cast_radars_at(pos, walls, obstacles)
        f, fl, l, lb, b, rb, r, fr = [self.radars[i][1] for i in range(8)]

        # leader detection
        lead = None; lead_gap = 9999; lead_obj = None
        for o in obstacles:
            if hasattr(o,'pos_x'): ox, oy = o.pos_x, o.pos_y
            else: ox, oy = o.position.x, o.position.y
            if oy < self.pos_y - 10 and abs(ox - self.pos_x) < (LANE_WIDTH * 0.6):
                gap_center = self.pos_y - oy
                if gap_center < lead_gap:
                    lead_gap = gap_center; lead = (o, ox, oy, gap_center); lead_obj = o
        if lead is not None and lead_gap < 220:
            # if leader is nearly stopped, join queue
            if getattr(lead_obj,'speed',0) < STOP_SPEED_FOR_LEAD and lead_gap < LEAD_QUEUE_DIST:
                self.stop_lock = True
                self.stop_lock_timer = max(getattr(self,'stop_lock_timer',0), MIN_STOP_LOCK_FRAMES)
                self.speed = 0.0
                self.lane_change_cd = max(self.lane_change_cd, 3*FPS)
                self.opportunistic_timer = 6*FPS

        # if stop_lock engaged, enforce and skip maneuvers
        if getattr(self,'stop_lock', False):
            self.speed = 0.0
            return

        # intent decrement
        if getattr(self,'intent_timer',0) > 0:
            self.intent_timer = max(0, self.intent_timer - 1)
            if self.intent_timer == 0:
                intent_lane_idx = getattr(self,'intent_lane', None)
                if intent_lane_idx is not None:
                    lane_x = LANE_CENTERS[int(intent_lane_idx)]
                    proj_clear = is_target_lane_clear(self.pos_x, self.pos_y, lane_x, obstacles, player_world_speed=player_speed)
                    blocked = any(abs(n.rect.centerx - lane_x) < 40 and n.rect.centery < self.pos_y + 140 for n in obstacles)
                    reserved = is_lane_reserved(intent_lane_idx, self.pos_y, obstacles + [self]) or is_stopped_vehicle_in_lane(lane_x, self.pos_y, obstacles, y_radius=160, speed_thresh=0.6)
                    if proj_clear and not blocked and not reserved:
                        blinker_dir = -1 if intent_lane_idx < self.lane else 1
                        self.lane = intent_lane_idx; self.target_x = lane_x; self.blinker = blinker_dir; self.lane_change_cd = NPC_LC_COOLDOWN_AFTER
                    self.intent_lane=None; self.intent_timer=0

        # lane-change/opportunistic
        self.lane_change_cd = max(0, self.lane_change_cd - 1)
        if lead is not None and lead_gap < 220 and self.lane_change_cd <= 0:
            candidate_map = {-1: fl, 0: f, 1: fr}
            best_delta=0; best_score=candidate_map[0]
            for d in (-1,1):
                cand_lane = self.lane + d
                if 0 <= cand_lane < NUM_LANES:
                    sc = candidate_map[d]
                    if sc > best_score: best_score=sc; best_delta=d
            front_blocked = f < max(80, 100 + int(self.speed * 4))
            dynamic_score_req = SCORE_DIFF_REQ if not front_blocked else max(12, SCORE_DIFF_REQ // 2)
            self.debug_best_score = best_score; self.debug_benefit = best_score - f; self.debug_front_blocked = front_blocked
            if best_delta != 0:
                lane_idx = self.lane + best_delta; lane_x = LANE_CENTERS[lane_idx]
                left_req_l,left_req_lb = BASE_SIDE_REQ, BASE_SIDE_REQ_LB
                right_req_r,right_req_rb = BASE_SIDE_REQ, BASE_SIDE_REQ_LB
                if any(lt.state=="RED" and 0 < (lt.stop_line_y - (self.pos_y - CAR_SIZE[1]/2)) < RED_SOFT_NO_LC for lt in traffic_lights):
                    left_req_l += 40; left_req_lb += 30; right_req_r += 40; right_req_rb += 30
                safe_forward_margin = max(f + 20, 80)
                if best_delta == -1:
                    cond_side = (l > left_req_l and lb > left_req_lb and fl > safe_forward_margin)
                else:
                    cond_side = (r > right_req_r and rb > right_req_rb and fr > safe_forward_margin)
                stopped_in_lane = is_stopped_vehicle_in_lane(lane_x, self.pos_y, obstacles, y_radius=160, speed_thresh=0.6)
                proj_clear = is_target_lane_clear(self.pos_x, self.pos_y, lane_x, obstacles, player_world_speed=player_speed)
                blocked = any(abs(n.rect.centerx - lane_x) < 40 and n.rect.centery < self.pos_y + 140 for n in obstacles)
                reserved = is_lane_reserved(lane_idx, self.pos_y, obstacles) or stopped_in_lane
                self.debug_proj_clear = proj_clear; self.debug_blocked = blocked; self.debug_reserved = reserved
                eager_cond = front_blocked and best_score > max(110, f + dynamic_score_req//2)
                if (cond_side and proj_clear and not blocked and not reserved) or (eager_cond and proj_clear and not reserved):
                    side_len = fl if best_delta == -1 else fr
                    if cond_side and proj_clear and not blocked and not reserved and side_len >= OPPORTUNISTIC_COMMIT_SIDE:
                        blinker_dir = -1 if lane_idx < self.lane else 1
                        self.lane = lane_idx; self.target_x = lane_x; self.blinker = blinker_dir; self.lane_change_cd = NPC_LC_COOLDOWN_AFTER
                    else:
                        self.intent_lane = lane_idx; self.intent_timer = random.randint(INTENT_MIN_DELAY, INTENT_MAX_DELAY)
                else:
                    if not front_blocked and not reserved and not blocked and cond_side:
                        benefit = best_score - f
                        side_ok = (best_delta == -1 and fl >= OPPORTUNISTIC_MIN_SIDE_INTENT) or (best_delta == 1 and fr >= OPPORTUNISTIC_MIN_SIDE_INTENT)
                        if benefit >= OPPORTUNISTIC_DIFF_INTENT and side_ok:
                            self.intent_lane = lane_idx; self.intent_timer = random.randint(*OPPORTUNISTIC_INTENT_DELAY)

        # resume handling
        if getattr(self,'resume_timer',0) > 0:
            self.resume_timer -= 1
            self.speed = 0.0
            return

        # follow & speed update
        target_v = self.max_speed
        self.debug_desired_gap = 0.0; self.debug_lead_id=None
        if lead is not None:
            lead_center_y = lead[2]; lead_rear_y = lead_center_y + (CAR_SIZE[1]/2)
            self_front_y = self.pos_y - (CAR_SIZE[1]/2)
            gap_pixels = self_front_y - lead_rear_y
            desired_gap = 40 + max(0, self.speed * 2.5); self.debug_desired_gap = desired_gap
            if hasattr(lead_obj,'id'): self.debug_lead_id = f"NPC{lead_obj.id}"
            else: self.debug_lead_id = "PLAYER"
            lead_speed = getattr(lead_obj,'speed',0)
            if gap_pixels < desired_gap:
                target_follow_speed = max(0.0, min(lead_speed, (gap_pixels - 10) / 10))
                dec = max(-1.2, target_follow_speed - self.speed)
                if dec < 0: self.speed += dec
                else: self.speed = min(self.speed + 0.1, target_follow_speed)
            else:
                self.speed = min(self.speed + 0.1, target_v)
            if gap_pixels < -4:
                other_rect = lead_obj.rect; gap_margin = 6
                desired_top = other_rect.bottom + gap_margin
                desired_center_y = desired_top + (CAR_SIZE[1]/2)
                self.pos_y += (desired_center_y - self.pos_y) * 0.6
                self.speed = min(self.speed, lead_speed)
        else:
            self.speed = min(self.speed + 0.1, target_v)

        # lateral + vertical integration
        if abs(self.pos_x - self.target_x) < 1.0: self.blinker = 0
        dx = self.target_x - self.pos_x
        if abs(dx) > 1: self.pos_x += (2.2 if dx > 0 else -2.2)
        self.pos_y += (player_speed - self.speed)
        self.rect.center = (self.pos_x, self.pos_y)

        # collision protection
        for obj in obstacles:
            other_rect = obj.rect
            if other_rect is None: continue
            if self.rect.colliderect(other_rect) and other_rect.centery < self.rect.centery:
                gap_margin = 4; desired_top = other_rect.bottom + gap_margin
                desired_center_y = desired_top + (CAR_SIZE[1]/2)
                self.pos_y += (desired_center_y - self.pos_y) * 0.6
                other_speed = getattr(obj,'speed',0)
                self.speed = min(self.speed, other_speed)
                self.blinker = 0
                self.rect.center = (self.pos_x, self.pos_y)

    def draw(self, screen):
        pygame.draw.rect(screen, self.color, self.rect, border_radius=6)
        if getattr(self,'intent_lane',None) is not None and getattr(self,'intent_timer',0) > 0:
            pygame.draw.polygon(screen, (255,200,0), [(self.rect.centerx,self.rect.top-8),(self.rect.centerx-6,self.rect.top+2),(self.rect.centerx+6,self.rect.top+2)])
        if self.blinker != 0 and (pygame.time.get_ticks() // 300) % 2 == 0:
            bx = self.rect.left if self.blinker == -1 else self.rect.right - 8
            pygame.draw.rect(screen, ORANGE, (bx, self.rect.top + 5, 8, 8)); pygame.draw.rect(screen, ORANGE, (bx, self.rect.bottom - 13, 8, 8))

# UI / main loop (unchanged)
def draw_ui(screen, car, traffic_lights, f_m, f_l, f_t, npcs):
    pygame.draw.rect(screen, UI_BG, (GAME_WIDTH, 0, UI_WIDTH, HEIGHT))
    pygame.draw.line(screen, WHITE, (GAME_WIDTH, 0), (GAME_WIDTH, HEIGHT), 2)
    screen.blit(f_t.render("V2X TRAFFIC SIM", True, YELLOW), (GAME_WIDTH + 15, 30))
    y = 85
    light_s = f"{car.incoming_light.state}" if car.incoming_light else "NO SIGNAL"
    screen.blit(f_m.render(f"Next Signal: {light_s}", True, WHITE), (GAME_WIDTH + 20, y))
    y += 28
    if car.incoming_dist is not None:
        screen.blit(f_m.render(f"Dist to stop: {int(car.incoming_dist)} px", True, WHITE), (GAME_WIDTH + 20, y))
    else:
        screen.blit(f_m.render("Dist to stop: N/A", True, WHITE), (GAME_WIDTH + 20, y))
    y += 30
    screen.blit(f_m.render(f"AI Speed: {car.speed:.1f} km/h", True, WHITE), (GAME_WIDTH + 20, y))
    y += 30
    screen.blit(f_m.render(f"Distance: {int(car.distance_traveled)} m", True, WHITE), (GAME_WIDTH + 20, y))
    y += 45
    status = ("ALIVE", GREEN) if car.alive else ("CRASHED", RED)
    screen.blit(f_t.render(status[0], True, status[1]), (GAME_WIDTH + 20, y))
    y += 65
    screen.blit(f_m.render("360 Sensor Array:", True, GRAY), (GAME_WIDTH + 20, y))
    for i, r in enumerate(car.radars):
        col, row = i % 2, i // 2
        screen.blit(f_l.render(f"S{i}: {r[1]}", True, WHITE), (GAME_WIDTH + 20 + col * 115, y + 30 + row * 28))
    if DEBUG:
        y += 120
        screen.blit(f_m.render("NPC DEBUG:", True, YELLOW), (GAME_WIDTH + 20, y))
        y += 24
        for n in npcs[:8]:
            inc_state = getattr(n, 'incoming_light', None)
            inc_name = inc_state.state if inc_state is not None else "None"
            stop_s = getattr(n, 'stop_lock', False)
            info = f"NPC{n.id}: v={getattr(n,'speed',0):.1f} stop={stop_s} inc={inc_name} it={getattr(n,'intent_lane',None)} it_t={getattr(n,'intent_timer',0)}"
            screen.blit(f_l.render(info, True, WHITE), (GAME_WIDTH + 20, y))
            y += 18

def reset():
    return Car(GAME_WIDTH // 2, HEIGHT - 150), [], [], 0

def main():
    global DEBUG
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("Traffic Sim - strict stop v5")
    clock = pygame.time.Clock()
    f_t, f_m, f_l = pygame.font.SysFont('Arial', 22, True), pygame.font.SysFont('Arial', 18), pygame.font.SysFont('Arial', 14)

    player_car, npcs, traffic_lights, lane_offset = reset()
    walls = [pygame.Rect(0,0,ROAD_X,HEIGHT), pygame.Rect(ROAD_X + ROAD_WIDTH, 0, ROAD_X, HEIGHT)]
    show_radar, spawn_timer, light_counter = True, 0, 0

    while True:
        try:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    pygame.quit(); return
                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_a: player_car.auto_mode = not player_car.auto_mode
                    if event.key == pygame.K_r: player_car, npcs, traffic_lights, lane_offset = reset()
                    if event.key == pygame.K_l: show_radar = not show_radar
                    if event.key == pygame.K_d: DEBUG = not DEBUG
                    if event.key == pygame.K_q: pygame.quit(); return

            player_car.handle_input(npcs, walls)

            if player_car.alive:
                lane_offset = (lane_offset + player_car.speed) % 40
                spawn_timer += 1; light_counter += player_car.speed
                if light_counter > LIGHT_SPAWN_DIST:
                    y = -300 + random.randint(-80, 80)
                    traffic_lights.append(TrafficLight(y)); light_counter = 0
                if spawn_timer > 45 and random.random() < 0.06:
                    lane = random.randint(0, 2)
                    if not any(abs(getattr(n,'pos_y', -9999) - (-100)) < 250 and getattr(n,'lane', None) == lane for n in npcs):
                        n = NPC_Car(lane, -100); n.rect.center = (n.pos_x, n.pos_y); npcs.append(n); spawn_timer = 0
                for n in npcs[:]:
                    n.update(player_car.speed, npcs, player_car, traffic_lights, walls)
                    n.rect.center = (n.pos_x, n.pos_y)
                    if n.pos_y > NPC_REMOVE_BOTTOM or n.pos_y < NPC_REMOVE_TOP: npcs.remove(n)
                for lt in traffic_lights[:]:
                    lt.update(player_car.speed)
                    if lt.y > HEIGHT + 200: traffic_lights.remove(lt)
            else:
                if pygame.time.get_ticks() % 2000 < 20: player_car, npcs, traffic_lights, lane_offset = reset()

            player_car.update(walls, npcs, traffic_lights)
            if player_car.auto_mode: player_car.ai_control(npcs, walls)

            screen.fill(BLACK)
            pygame.draw.rect(screen, (40,90,40), (0,0,ROAD_X,HEIGHT)); pygame.draw.rect(screen, (40,90,40), (ROAD_X+ROAD_WIDTH,0,ROAD_X,HEIGHT))
            pygame.draw.line(screen, WHITE, (ROAD_X,0),(ROAD_X,HEIGHT),5); pygame.draw.line(screen, WHITE, (ROAD_X+ROAD_WIDTH,0),(ROAD_X+ROAD_WIDTH,HEIGHT),5)
            for i in range(1, NUM_LANES):
                x = ROAD_X + i * LANE_WIDTH
                for y in range(-50, HEIGHT, 40): pygame.draw.line(screen, GRAY, (x, y + lane_offset), (x, y + lane_offset + 25), 2)
            for lt in traffic_lights: lt.draw(screen)
            for n in npcs: n.draw(screen)
            player_car.draw(screen, show_radar)
            draw_ui(screen, player_car, traffic_lights, f_m, f_l, f_t, npcs)
            pygame.display.flip()
            clock.tick(FPS)
        except Exception:
            traceback.print_exc()
            pygame.quit()
            raise

if __name__ == "__main__":
    main()