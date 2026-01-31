import pygame
import math
import random
import sys
import traceback
from typing import List

# --- 常數設定 ---
GAME_WIDTH, UI_WIDTH = 500, 250 
WIDTH, HEIGHT = GAME_WIDTH + UI_WIDTH, 600
CAR_SIZE, FPS = (40, 80), 60

LANE_WIDTH = 80
NUM_LANES = 3
ROAD_WIDTH = LANE_WIDTH * NUM_LANES  
ROAD_X = (GAME_WIDTH - ROAD_WIDTH) // 2 
LANE_CENTERS = [ROAD_X + i * LANE_WIDTH + LANE_WIDTH // 2 for i in range(NUM_LANES)]

# 預計算雷達角 (以 degree list 保持一致)
RADAR_ANGLES = [0, 45, 90, 135, 180, 225, 270, 315]
_RADAR_SIN_COS = [(math.cos(math.radians(90 + a)), -math.sin(math.radians(90 + a))) for a in RADAR_ANGLES]

# 顏色定義
WHITE, BLACK = (255, 255, 255), (20, 20, 20)
RED, GREEN, YELLOW, ORANGE = (255, 0, 0), (0, 255, 0), (255, 255, 0), (255, 165, 0)
DARK_RED, DARK_GREEN, DARK_YELLOW = (60, 0, 0), (0, 60, 0), (60, 60, 0)
GRAY, UI_BG = (100, 100, 100), (30, 30, 40)

# 顯示 debug（按 'd' 開關）
DEBUG = False

# 紅綠燈生成控制
LIGHT_SPAWN_DIST = 1800

# 可調參數（方��� tuning）
SEARCH_BASE = 1500              
SEARCH_SPEED_FACTOR = 180       
RED_HARD_NO_LC = 120            
RED_SOFT_NO_LC = 320            
MIN_SPEED_ALLOW_LC = 3.0        
SCORE_DIFF_REQ = 28             
BASE_SIDE_REQ = 95              
BASE_SIDE_REQ_LB = 80           
BRAKE_RATE = 3.0                
EMERGENCY_MARGIN = 1.2          

# NPC 特定：調整換道冷卻與安全檢查參數
NPC_LC_COOLDOWN = (80, 220)    
NPC_LC_COOLDOWN_AFTER = 120     

# Lane-change projection parameters
PROJ_SECONDS = 0.8   # project ~0.8s into future to check lane clearance
PROJ_FRAMES = max(1, int(PROJ_SECONDS * FPS))
FORWARD_CLEARANCE_PX = 160  # forward clearance requirement in pixels

# 意圖保留半徑（避免附近多車同時 intent）
INTENT_Y_RADIUS = 200
INTENT_MIN_DELAY = 8
INTENT_MAX_DELAY = 26

# Opportunistic change params (new)
OPPORTUNISTIC_DIFF = 18        # when side lane score beats front by this, consider opportunistic change
OPPORTUNISTIC_MIN_SIDE = 100   # side radar minimum distance to consider opportunistic
OPPORTUNISTIC_INTENT_DELAY = (6, 14)  # randomized short delay for opportunistic intent

# 全域 NPC id 產生
_global_npc_id = 1
def next_npc_id():
    global _global_npc_id
    nid = _global_npc_id
    _global_npc_id += 1
    return nid

# 共用 radar casting：回傳 8 個雷達 (x,y), length
def cast_radars_at(pos: pygame.math.Vector2, walls: List[pygame.Rect], obstacles):
    radars = []
    # 使用預計算的 cos/sin 加速
    for (dx_unit, dy_unit) in _RADAR_SIN_COS:
        length = 0
        x, y = float(pos.x), float(pos.y)
        while length < 200:
            x += dx_unit * 5; y += dy_unit * 5; length += 5
            p = pygame.Rect(x-2, y-2, 4, 4)
            collided = False
            for o in obstacles:
                if getattr(o, 'rect', None) is None: continue
                if o.rect.colliderect(p):
                    collided = True
                    break
            if any(w.colliderect(p) for w in walls) or collided:
                break
        radars.append(((x, y), int(length)))
    return radars

def is_target_lane_clear(caller_x, caller_y, target_lane_x, obstacles, player_world_speed, proj_frames=PROJ_FRAMES, forward_px=FORWARD_CLEARANCE_PX):
    for o in obstacles:
        ox = getattr(o, 'pos_x', None)
        oy = getattr(o, 'pos_y', None)
        if ox is None:
            ox = o.position.x
            oy = o.position.y
        if abs(ox - target_lane_x) < (LANE_WIDTH * 0.55):
            obj_speed = getattr(o, 'speed', 0)
            future_y = oy + proj_frames * (player_world_speed - obj_speed)
            if future_y < caller_y + forward_px:
                return False
    return True

def is_lane_reserved(target_lane_idx, caller_y, vehicles, y_radius=INTENT_Y_RADIUS):
    if target_lane_idx is None: return False
    for v in vehicles:
        intent = getattr(v, 'intent_lane', None)
        if intent == target_lane_idx and getattr(v, 'intent_timer', 0) > 0:
            vy = getattr(v, 'pos_y', None)
            if vy is None:
                vy = v.position.y
            if abs(vy - caller_y) < y_radius:
                return True
    return False

class TrafficLight:
    def __init__(self, y):
        self.x = ROAD_X - 50
        self.y = y
        self.state = random.choices(["GREEN", "YELLOW", "RED"], weights=[0.6, 0.2, 0.2])[0]
        self.durations = {"GREEN": 200, "YELLOW": 100, "RED": 450}
        if self.state == "RED":
            self.timer = random.randint(0, max(0, int(self.durations["RED"] * 0.25)))
        else:
            self.timer = random.randint(0, max(0, self.durations[self.state]-1))
        self.stop_line_y = y + 120

    def update(self, player_speed):
        self.y += player_speed
        self.stop_line_y += player_speed
        self.timer += 1
        if self.timer >= self.durations[self.state]:
            self.timer = 0
            cycle = ["GREEN", "YELLOW", "RED"]
            self.state = cycle[(cycle.index(self.state) + 1) % 3]

    def draw(self, screen):
        pygame.draw.line(screen, WHITE, (ROAD_X, self.stop_line_y), (ROAD_X + ROAD_WIDTH, self.stop_line_y), 5)
        box = pygame.Rect(self.x, self.y, 40, 100)
        pygame.draw.rect(screen, (30, 30, 30), box, border_radius=5)
        pygame.draw.circle(screen, RED if self.state == "RED" else DARK_RED, (self.x+10, self.y+20), 10)
        pygame.draw.circle(screen, YELLOW if self.state == "YELLOW" else DARK_YELLOW, (self.x+10, self.y+50), 10)
        pygame.draw.circle(screen, GREEN if self.state == "GREEN" else DARK_GREEN, (self.x+10, self.y+80), 10)

class Car:
    def __init__(self, x, y):
        self.original_image = pygame.Surface(CAR_SIZE, pygame.SRCALPHA)
        pygame.draw.rect(self.original_image, GREEN, (0, 0, CAR_SIZE[0], CAR_SIZE[1]), border_radius=6)
        pygame.draw.rect(self.original_image, YELLOW, (5, 0, 12, 6))
        self.image = self.original_image
        self.rect = self.image.get_rect(center=(x, y))
        self.mask = pygame.mask.from_surface(self.image)
        self.position = pygame.math.Vector2(x, y)
        self.angle = 0 
        self.speed = 0 
        self.max_speed = 15 
        self.radars = [] 
        self.alive = True
        self.distance_traveled = 0
        self.auto_mode = True 
        self.target_lane = 1 
        self.lane_change_cd = 0 
        self.blinker = 0
        self.incoming_light = None
        self.incoming_dist = None
        self.intent_lane = None
        self.intent_timer = 0
        # debug diagnostics
        self.debug_best_score = 0
        self.debug_benefit = 0
        self.debug_proj_clear = False
        self.debug_reserved = False
        self.debug_blocked = False
        self.debug_front_blocked = False

    def ai_control(self, npcs, walls):
        if not self.alive or len(self.radars) < 8:
            return
        f, fl, l, lb, b, rb, r, fr = [self.radars[i][1] for i in range(8)]

        # 1. 速度控制（包含 incoming_light）
        target_v = self.max_speed
        allow_lane_change = True
        target_v_from_light = self.max_speed

        if self.incoming_light and self.incoming_dist is not None:
            dist_to_stop = self.incoming_dist
            if self.incoming_light.state in ["RED", "YELLOW"] and dist_to_stop > 0:
                target_v_from_light = max(0, (dist_to_stop - 20) / 10)
                target_v = min(target_v, target_v_from_light)

            if self.incoming_light.state == "RED" and dist_to_stop <= max(self.speed * EMERGENCY_MARGIN, 8):
                self.speed = 0
                allow_lane_change = False
                self.blinker = 0
            else:
                if self.incoming_light.state == "RED":
                    if 0 < dist_to_stop < RED_HARD_NO_LC:
                        allow_lane_change = False
                    elif 0 < dist_to_stop < RED_SOFT_NO_LC:
                        if target_v_from_light <= MIN_SPEED_ALLOW_LC:
                            allow_lane_change = False

        # 前方障礙物影響速度
        safe_gap = 100 + (self.speed * 6)
        obs_v = self.max_speed
        if f < 65:
            obs_v = 0 if f < 50 else 4.0
        elif f < safe_gap:
            obs_v = 5.0

        target_v = min(target_v, obs_v)
        if self.speed < target_v:
            self.speed = min(self.speed + 0.15, self.max_speed)
        else:
            self.speed = max(self.speed - BRAKE_RATE, target_v)

        # decrement intent timer if any
        if getattr(self, 'intent_timer', 0) > 0:
            self.intent_timer = max(0, self.intent_timer - 1)
            if self.intent_timer == 0:
                intent_lane_idx = getattr(self, 'intent_lane', None)
                if intent_lane_idx is not None:
                    lane_x = LANE_CENTERS[int(intent_lane_idx)]
                    obstacles = list(npcs)
                    proj_clear = is_target_lane_clear(self.position.x, self.position.y, lane_x, obstacles, player_world_speed=self.speed)
                    blocked = any(abs(n.rect.centerx - lane_x) < 40 and n.rect.centery < self.rect.centery + 140 for n in npcs)
                    reserved = is_lane_reserved(intent_lane_idx, self.position.y, [self] + list(npcs))
                    if proj_clear and not blocked and not reserved:
                        self.target_lane = intent_lane_idx
                        self.lane_change_cd = 60
                    self.intent_lane = None
                    self.intent_timer = 0

        # 2. 換道決策（相鄰車道） — 使用 projection check and dynamic threshold
        self.lane_change_cd = max(0, self.lane_change_cd - 1)
        current_lane_x = LANE_CENTERS[self.target_lane]

        front_blocked = f < min(80, safe_gap)
        dynamic_score_req = SCORE_DIFF_REQ if not front_blocked else max(12, SCORE_DIFF_REQ // 2)

        # reset debug diagnostics
        self.debug_best_score = 0
        self.debug_benefit = 0
        self.debug_proj_clear = False
        self.debug_reserved = False
        self.debug_blocked = False
        self.debug_front_blocked = front_blocked

        if allow_lane_change and self.lane_change_cd == 0 and abs(self.position.x - current_lane_x) < 5:
            candidate_map = {-1: fl, 0: f, 1: fr}
            best_delta = 0
            best_score = candidate_map[0]
            for d in (-1, 1):
                cand_lane = self.target_lane + d
                if 0 <= cand_lane < NUM_LANES:
                    score = candidate_map[d]
                    if score > best_score:
                        best_score = score
                        best_delta = d

            self.debug_best_score = best_score
            self.debug_benefit = best_score - f

            if best_delta != 0:
                lane_idx = self.target_lane + best_delta
                lane_x = LANE_CENTERS[lane_idx]
                cond_primary = best_score > f + dynamic_score_req
                cond_secondary = (front_blocked and best_score > max(100, f + dynamic_score_req//2))

                if cond_primary or cond_secondary:
                    left_req_l, left_req_lb = BASE_SIDE_REQ, BASE_SIDE_REQ_LB
                    right_req_r, right_req_rb = BASE_SIDE_REQ, BASE_SIDE_REQ_LB

                    if self.incoming_light and self.incoming_light.state == "RED" and self.incoming_dist is not None and self.incoming_dist < RED_SOFT_NO_LC:
                        left_req_l += 40; left_req_lb += 30
                        right_req_r += 40; right_req_rb += 30

                    safe_forward_margin = max(f + 20, 80)

                    if best_delta == -1:
                        cond_side = (l > left_req_l and lb > left_req_lb and fl > safe_forward_margin)
                    else:
                        cond_side = (r > right_req_r and rb > right_req_rb and fr > safe_forward_margin)

                    obstacles = list(npcs)
                    proj_clear = is_target_lane_clear(self.position.x, self.position.y, lane_x, obstacles, player_world_speed=self.speed)
                    blocked = any(abs(n.rect.centerx - lane_x) < 40 and n.rect.centery < self.rect.centery + 140 for n in npcs)
                    reserved = is_lane_reserved(lane_idx, self.position.y, [self] + list(npcs))

                    self.debug_proj_clear = proj_clear
                    self.debug_blocked = blocked
                    self.debug_reserved = reserved

                    # primary safety + reservation check
                    if cond_side and proj_clear and not blocked and not reserved:
                        self.intent_lane = lane_idx
                        self.intent_timer = random.randint(INTENT_MIN_DELAY, INTENT_MAX_DELAY)
                    else:
                        # opportunistic branch: when not front_blocked but side is clearly better, allow short intent
                        if not front_blocked and not reserved and not blocked and cond_side:
                            benefit = best_score - f
                            side_ok = (best_delta == -1 and fl > OPPORTUNISTIC_MIN_SIDE) or (best_delta == 1 and fr > OPPORTUNISTIC_MIN_SIDE)
                            if benefit >= OPPORTUNISTIC_DIFF and side_ok:
                                self.intent_lane = lane_idx
                                self.intent_timer = random.randint(*OPPORTUNISTIC_INTENT_DELAY)

        # 保留較短的閾值以延長方向燈可見性
        target_lane_x = LANE_CENTERS[self.target_lane]
        dx = target_lane_x - self.position.x
        if abs(dx) < 1.0:
            self.blinker = 0

        # 3. 平滑橫向位移
        if abs(dx) > 0.5:
            lat_v = max(-3.0, min(3.0, dx * 0.12))
            self.position.x += lat_v
            self.angle = -6 * (lat_v / 3.0)
            if dx > 0:
                self.blinker = 1
            else:
                self.blinker = -1
        else:
            self.angle = 0
            self.position.x = target_lane_x

    def handle_input(self, npcs, walls):
        if not self.alive: return
        if self.auto_mode:
            self.ai_control(npcs, walls)
            return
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

        self.incoming_light = None
        self.incoming_dist = None
        candidates = [(lt, lt.stop_line_y - self.rect.top) for lt in traffic_lights if lt.stop_line_y > self.rect.top]
        if candidates:
            lt, dist = min(candidates, key=lambda x: x[1])
            if 0 < dist < dynamic_search:
                self.incoming_light = lt
                self.incoming_dist = dist

        obstacles = list(npcs)
        self.radars = cast_radars_at(self.position, walls, obstacles)

        if self.alive:
            self.distance_traveled += self.speed

    def check_collision(self, walls, npcs):
        if self.position.x < ROAD_X + 20 or self.position.x > ROAD_X + ROAD_WIDTH - 20:
            self.alive = False
            return
        for npc in npcs:
            if self.mask.overlap(npc.mask, (npc.rect.x - self.rect.x, npc.rect.y - self.rect.y)):
                self.alive = False
                break

    def draw(self, screen, show_radar):
        screen.blit(self.image, self.rect)
        # show intent marker if set
        if getattr(self, 'intent_lane', None) is not None and getattr(self, 'intent_timer', 0) > 0:
            color = (255, 200, 0)
            pygame.draw.polygon(screen, color, [(self.rect.centerx, self.rect.top-8),(self.rect.centerx-6,self.rect.top+2),(self.rect.centerx+6,self.rect.top+2)])
        if self.blinker != 0 and (pygame.time.get_ticks() // 300) % 2 == 0:
            bx = self.rect.left if self.blinker == -1 else self.rect.right - 8
            pygame.draw.rect(screen, ORANGE, (bx, self.rect.top + 5, 8, 8))
            pygame.draw.rect(screen, ORANGE, (bx, self.rect.bottom - 13, 8, 8))
        if not self.alive:
            ov = pygame.Surface(self.rect.size, pygame.SRCALPHA); ov.fill((255,0,0,130)); screen.blit(ov, self.rect)
        if show_radar:
            for r in self.radars:
                c = RED if r[1] < 60 else (YELLOW if r[1] < 120 else GREEN)
                pygame.draw.line(screen, c, self.position, r[0], 1)

class NPC_Car:
    def __init__(self, lane, y):
        self.id = next_npc_id()
        self.lane = lane
        self.target_x = float(LANE_CENTERS[lane])
        self.pos_x, self.pos_y = self.target_x, float(y)
        self.rect = pygame.Rect(0, 0, CAR_SIZE[0], CAR_SIZE[1])
        self.speed = random.uniform(7, 12)
        self.max_speed = self.speed
        self.color = (random.randint(100, 200), random.randint(100, 255), 255)
        self.image = pygame.Surface(CAR_SIZE); self.image.fill(self.color)
        self.mask = pygame.mask.from_surface(self.image)
        self.lane_change_cd = random.randint(NPC_LC_COOLDOWN[0], NPC_LC_COOLDOWN[1])
        self.blinker = 0
        self.intent_lane = None
        self.intent_timer = 0
        self.debug_target_v = 0.0
        self.debug_desired_gap = 0.0
        self.debug_lead_id = None

    def update(self, player_speed, npcs, player_car, traffic_lights, walls):
        # 1. 信號遵從
        target_v = self.max_speed
        for lt in traffic_lights:
            dist = lt.stop_line_y - (self.pos_y - CAR_SIZE[1] / 2)
            if lt.state in ["RED", "YELLOW"] and 0 < dist < 280:
                target_v = max(0, (dist - 20) / 10)
                break
        self.debug_target_v = target_v

        # 2. radar consistency
        obstacles = [player_car] + [n for n in npcs if n != self]
        radars = cast_radars_at(pygame.math.Vector2(self.pos_x, self.pos_y), walls, obstacles)
        f, fl, l, lb, b, rb, r, fr = [radars[i][1] for i in range(8)]

        # 3. 前車偵測
        lead = None
        lead_gap = 9999
        lead_obj = None
        for o in obstacles:
            if hasattr(o, 'pos_x'):
                ox, oy = o.pos_x, o.pos_y
            else:
                ox, oy = o.position.x, o.position.y
            if oy < self.pos_y - 10 and abs(ox - self.pos_x) < (LANE_WIDTH * 0.6):
                gap_center = self.pos_y - oy
                if gap_center < lead_gap:
                    lead_gap = gap_center
                    lead = (o, ox, oy, gap_center)
                    lead_obj = o

        blocking = False
        if lead is not None and lead_gap < 220:
            blocking = True

        # decrement intent timer like AI
        if getattr(self, 'intent_timer', 0) > 0:
            self.intent_timer = max(0, self.intent_timer - 1)
            if self.intent_timer == 0:
                intent_lane_idx = getattr(self, 'intent_lane', None)
                if intent_lane_idx is not None:
                    lane_x = LANE_CENTERS[int(intent_lane_idx)]
                    proj_clear = is_target_lane_clear(self.pos_x, self.pos_y, lane_x, obstacles, player_world_speed=player_speed)
                    blocked = any(abs(n.rect.centerx - lane_x) < 40 and n.rect.centery < self.pos_y + 140 for n in obstacles)
                    reserved = is_lane_reserved(intent_lane_idx, self.pos_y, obstacles + [self])
                    if proj_clear and not blocked and not reserved:
                        self.lane = intent_lane_idx
                        self.target_x = lane_x
                        self.blinker = -1 if intent_lane_idx < self.lane else 1
                        self.lane_change_cd = NPC_LC_COOLDOWN_AFTER
                    self.intent_lane = None
                    self.intent_timer = 0

        # 4. 嘗試換道
        self.lane_change_cd = max(0, self.lane_change_cd - 1)
        if blocking and self.lane_change_cd <= 0:
            candidate_map = {-1: fl, 0: f, 1: fr}
            best_delta = 0
            best_score = candidate_map[0]
            for d in (-1, 1):
                cand_lane = self.lane + d
                if 0 <= cand_lane < NUM_LANES:
                    score = candidate_map[d]
                    if score > best_score:
                        best_score = score
                        best_delta = d
            front_blocked = f < 80
            dynamic_score_req = SCORE_DIFF_REQ if not front_blocked else max(12, SCORE_DIFF_REQ // 2)
            if best_delta != 0:
                lane_idx = self.lane + best_delta
                lane_x = LANE_CENTERS[lane_idx]
                left_req_l, left_req_lb = BASE_SIDE_REQ, BASE_SIDE_REQ_LB
                right_req_r, right_req_rb = BASE_SIDE_REQ, BASE_SIDE_REQ_LB
                if any(lt.state == "RED" and 0 < (lt.stop_line_y - (self.pos_y - CAR_SIZE[1]/2)) < RED_SOFT_NO_LC for lt in traffic_lights):
                    left_req_l += 40; left_req_lb += 30
                    right_req_r += 40; right_req_rb += 30
                safe_forward_margin = max(f + 20, 80)
                if best_delta == -1:
                    cond_side = (l > left_req_l and lb > left_req_lb and fl > safe_forward_margin)
                else:
                    cond_side = (r > right_req_r and rb > right_req_rb and fr > safe_forward_margin)
                proj_clear = is_target_lane_clear(self.pos_x, self.pos_y, lane_x, obstacles, player_world_speed=player_speed)
                blocked = any(abs(n.rect.centerx - lane_x) < 40 and n.rect.centery < self.pos_y + 140 for n in obstacles)
                reserved = is_lane_reserved(lane_idx, self.pos_y, obstacles)
                eager_cond = front_blocked and best_score > max(110, f + dynamic_score_req//2)
                if (cond_side and proj_clear and not blocked and not reserved) or (eager_cond and proj_clear and not reserved):
                    # set intent
                    self.intent_lane = lane_idx
                    self.intent_timer = random.randint(INTENT_MIN_DELAY, INTENT_MAX_DELAY)
                else:
                    # opportunistic branch
                    if not front_blocked and not reserved and not blocked and cond_side:
                        benefit = best_score - f
                        side_ok = (best_delta == -1 and fl > OPPORTUNISTIC_MIN_SIDE) or (best_delta == 1 and fr > OPPORTUNISTIC_MIN_SIDE)
                        if benefit >= OPPORTUNISTIC_DIFF and side_ok:
                            self.intent_lane = lane_idx
                            self.intent_timer = random.randint(*OPPORTUNISTIC_INTENT_DELAY)

        # 5. 跟車與速度調整
        self.debug_desired_gap = 0.0
        self.debug_lead_id = None
        if lead is not None:
            lead_center_y = lead[2]
            lead_rear_y = lead_center_y + (CAR_SIZE[1] / 2)
            self_front_y = self.pos_y - (CAR_SIZE[1] / 2)
            gap_pixels = self_front_y - lead_rear_y
            desired_gap = 40 + max(0, self.speed * 2.5)
            self.debug_desired_gap = desired_gap
            if hasattr(lead_obj, 'id'):
                self.debug_lead_id = f"NPC{lead_obj.id}"
            else:
                self.debug_lead_id = "PLAYER"
            lead_speed = getattr(lead_obj, 'speed', 0)
            if gap_pixels < desired_gap:
                target_follow_speed = max(0.0, min(lead_speed, (gap_pixels - 10) / 10))
                dec = max(-1.2, target_follow_speed - self.speed)
                if dec < 0:
                    self.speed += dec
                else:
                    self.speed = min(self.speed + 0.1, target_follow_speed)
            else:
                self.speed = min(self.speed + 0.1, target_v)
            if gap_pixels < -4:
                other_rect = lead_obj.rect
                gap_margin = 6
                desired_top = other_rect.bottom + gap_margin
                desired_center_y = desired_top + (CAR_SIZE[1] / 2)
                self.pos_y += (desired_center_y - self.pos_y) * 0.6
                self.speed = min(self.speed, lead_speed)
        else:
            self.speed = min(self.speed + 0.1, target_v)

        # 6. 橫向移動（平滑）與延遲關閉 blinker
        if abs(self.pos_x - self.target_x) < 1.0:
            self.blinker = 0
        dx = self.target_x - self.pos_x
        if abs(dx) > 1:
            self.pos_x += (2.2 if dx > 0 else -2.2)

        # 7. 更新縱向位置
        self.pos_y += (player_speed - self.speed)
        self.rect.center = (self.pos_x, self.pos_y)

        # 8. 最後碰撞保護（平滑推開）
        for obj in obstacles:
            other_rect = obj.rect
            if other_rect is None: continue
            if self.rect.colliderect(other_rect):
                if other_rect.centery < self.rect.centery:
                    gap_margin = 4
                    desired_top = other_rect.bottom + gap_margin
                    desired_center_y = desired_top + (CAR_SIZE[1] / 2)
                    self.pos_y += (desired_center_y - self.pos_y) * 0.6
                    other_speed = getattr(obj, 'speed', 0)
                    self.speed = min(self.speed, other_speed)
                    self.blinker = 0
                    self.rect.center = (self.pos_x, self.pos_y)

    def draw(self, screen):
        pygame.draw.rect(screen, self.color, self.rect, border_radius=6)
        # draw intent triangle if intent active
        if getattr(self, 'intent_lane', None) is not None and getattr(self, 'intent_timer', 0) > 0:
            color = (255, 200, 0)
            pygame.draw.polygon(screen, color, [(self.rect.centerx, self.rect.top-8),(self.rect.centerx-6,self.rect.top+2),(self.rect.centerx+6,self.rect.top+2)])
        if self.blinker != 0 and (pygame.time.get_ticks() // 300) % 2 == 0:
            bx = self.rect.left if self.blinker == -1 else self.rect.right - 8
            pygame.draw.rect(screen, ORANGE, (bx, self.rect.top + 5, 8, 8))
            pygame.draw.rect(screen, ORANGE, (bx, self.rect.bottom - 13, 8, 8))

def draw_ui(screen, car, traffic_lights, f_m, f_l, f_t, npcs):
    pygame.draw.rect(screen, UI_BG, (GAME_WIDTH, 0, UI_WIDTH, HEIGHT))
    pygame.draw.line(screen, WHITE, (GAME_WIDTH, 0), (GAME_WIDTH, HEIGHT), 2)
    screen.blit(f_t.render("V2X TRAFFIC SIM", True, YELLOW), (GAME_WIDTH+20, 30))
    y = 85
    light_s = f"{car.incoming_light.state}" if car.incoming_light else "NO SIGNAL"
    screen.blit(f_m.render(f"Next Signal: {light_s}", True, WHITE), (GAME_WIDTH+20, y))
    y += 28
    if car.incoming_dist is not None:
        screen.blit(f_m.render(f"Dist to stop: {int(car.incoming_dist)} px", True, WHITE), (GAME_WIDTH+20, y))
    else:
        screen.blit(f_m.render(f"Dist to stop: N/A", True, WHITE), (GAME_WIDTH+20, y))
    y += 30
    screen.blit(f_m.render(f"AI Speed: {car.speed:.1f} km/h", True, WHITE), (GAME_WIDTH+20, y))
    y += 30
    screen.blit(f_m.render(f"Distance: {int(car.distance_traveled)} m", True, WHITE), (GAME_WIDTH+20, y))
    y += 45
    status = ("ALIVE", GREEN) if car.alive else ("CRASHED", RED)
    screen.blit(f_t.render(status[0], True, status[1]), (GAME_WIDTH+20, y))
    y += 65
    screen.blit(f_m.render("360 Sensor Array:", True, GRAY), (GAME_WIDTH+20, y))
    for i, r in enumerate(car.radars):
        col, row = i % 2, i // 2
        screen.blit(f_l.render(f"S{i}: {r[1]}", True, WHITE), (GAME_WIDTH+20+col*115, y+30+row*28))
    # Debug: 顯示每個 NPC 的 info
    if DEBUG:
        y += 120
        screen.blit(f_m.render("NPC DEBUG:", True, YELLOW), (GAME_WIDTH+20, y))
        y += 24
        for n in npcs[:8]:
            info = f"NPC{n.id}: v={getattr(n,'speed',0):.1f} best={getattr(n,'debug_best_score',0)} ben={getattr(n,'debug_benefit',0)} proj={getattr(n,'debug_proj_clear',False)} res={getattr(n,'debug_reserved',False)} it={getattr(n,'intent_lane',None)} it_t={getattr(n,'intent_timer',0)}"
            screen.blit(f_l.render(info, True, WHITE), (GAME_WIDTH+20, y))
            y += 18

def reset():
    return Car(GAME_WIDTH // 2, HEIGHT - 150), [], [], 0

def main():
    global DEBUG
    try:
        print("START: pygame.init()")
        pygame.init()
        print("pygame.init() done")

        print("Creating display")
        screen = pygame.display.set_mode((WIDTH, HEIGHT))
        pygame.display.set_caption("Integrated Autonomous Simulation")
        print("Display created")

        print("Creating clock and fonts")
        clock = pygame.time.Clock()
        global f_t, f_m, f_l
        f_t = pygame.font.SysFont('Arial', 22, True)
        f_m = pygame.font.SysFont('Arial', 18)
        f_l = pygame.font.SysFont('Arial', 14)
        print("Fonts created")

        print("Calling reset()")
        player_car, npcs, traffic_lights, lane_offset = reset()
        print("reset() done")

        walls = [pygame.Rect(0,0,ROAD_X,HEIGHT), pygame.Rect(ROAD_X+ROAD_WIDTH,0,ROAD_X,HEIGHT)]
        show_radar, spawn_timer, light_counter = True, 0, 0

        print("Entering main loop. Press 'd' to toggle debug, 'q' to quit.")
        running = True
        frame_count = 0
        while running:
            frame_count += 1
            if frame_count % 600 == 0:
                print(f"Main loop alive: frame {frame_count}, npcs={len(npcs)}, lights={len(traffic_lights)}, player_speed={player_car.speed:.1f}")

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                if event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_a: player_car.auto_mode = not player_car.auto_mode
                    if event.key == pygame.K_r: player_car, npcs, traffic_lights, lane_offset = reset()
                    if event.key == pygame.K_l: show_radar = not show_radar
                    if event.key == pygame.K_d: DEBUG = not DEBUG
                    if event.key == pygame.K_q:
                        print("Q pressed - quitting main loop")
                        running = False

            player_car.handle_input(npcs, walls)

            if player_car.alive:
                lane_offset = (lane_offset + player_car.speed) % 40
                spawn_timer += 1
                light_counter += player_car.speed
                if light_counter > LIGHT_SPAWN_DIST:
                    y = -220 + random.randint(-40, 40)
                    traffic_lights.append(TrafficLight(y))
                    light_counter = 0

                if spawn_timer > 35 and random.random() < 0.08:
                    lane = random.randint(0, 2)
                    if not any(abs(n.pos_y - (-100)) < 250 and n.lane == lane for n in npcs):
                        npcs.append(NPC_Car(lane, -100)); spawn_timer = 0

                for n in npcs[:]:
                    n.update(player_car.speed, npcs, player_car, traffic_lights, walls)
                    if n.pos_y > HEIGHT + 400 or n.pos_y < -1200: npcs.remove(n)
                for lt in traffic_lights[:]:
                    lt.update(player_car.speed)
                    if lt.y > HEIGHT + 200: traffic_lights.remove(lt)
            else:
                if pygame.time.get_ticks() % 2000 < 20:
                    player_car, npcs, traffic_lights, lane_offset = reset()

            player_car.update(walls, npcs, traffic_lights)
            if player_car.auto_mode:
                player_car.ai_control(npcs, walls)

            screen.fill(BLACK)
            pygame.draw.rect(screen, (40, 90, 40), (0,0,ROAD_X,HEIGHT))
            pygame.draw.rect(screen, (40, 90, 40), (ROAD_X+ROAD_WIDTH,0,ROAD_X,HEIGHT))
            pygame.draw.line(screen, WHITE, (ROAD_X, 0), (ROAD_X, HEIGHT), 5)
            pygame.draw.line(screen, WHITE, (ROAD_X+ROAD_WIDTH, 0), (ROAD_X+ROAD_WIDTH, HEIGHT), 5)
            for i in range(1, NUM_LANES):
                x = ROAD_X + i * LANE_WIDTH
                for y in range(-50, HEIGHT, 40): pygame.draw.line(screen, GRAY, (x, y + lane_offset), (x, y+lane_offset+25), 2)

            for lt in traffic_lights: lt.draw(screen)
            for n in npcs: n.draw(screen)
            player_car.draw(screen, show_radar)
            draw_ui(screen, player_car, traffic_lights, f_m, f_l, f_t, npcs)

            pygame.display.flip()
            clock.tick(FPS)

    except KeyboardInterrupt:
        print("KeyboardInterrupt: user requested abort")
    except Exception as e:
        print("Exception in main():", e)
        traceback.print_exc()
    finally:
        try:
            pygame.quit()
        except Exception:
            pass
        print("Exited cleanly")

if __name__ == "__main__":
    main()
