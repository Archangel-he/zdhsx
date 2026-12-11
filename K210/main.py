"""Copy this and the four companion .py modules to K210 /flash or SD root.
Run camera-only calibration with wheels lifted before a ground test.
"""
import sensor, image, time, lcd
from fpioa_manager import fm
from machine import UART
import traffic_config as cfg
from traffic_protocol import encode, LINE, RED, GREEN, CAMERA_OK, LINE_LEFT, LINE_RIGHT, LINE_SAMPLE
from sign_features import extract, classify, gray
from sign_templates import TEMPLATES

# Compatibility for a stale traffic_config module retained by the IDE.
# Keep wiring and existing calibration; only fill newly introduced settings.
_NEW_CONFIG_DEFAULTS = {
    'CAMERA_BRIGHTNESS': 2, 'CAMERA_CONTRAST': 1,
    'CAMERA_WARMUP_MS': 3000, 'SIGN_ADAPTIVE_GAP': 8,
    'DARK_L_LEVEL': 25, 'DARK_CONFIRM_FRAMES': 4,
    'DARK_EXPOSURE_US': 40000, 'DARK_GAIN_DB': 16,
    'BRIGHT_L_LEVEL': 80,
}
for _name in _NEW_CONFIG_DEFAULTS:
    if not hasattr(cfg, _name):
        setattr(cfg, _name, _NEW_CONFIG_DEFAULTS[_name])
        print('OLD CONFIG: default applied:', _name, '- update all five files and reset')
print('CONFIG LOADED:', getattr(cfg, '__file__', 'traffic_config'))

# Embedded Chinese bitmap labels: no board font library or extra file needed.
# Glyph order: STOP, YIELD, STRAIGHT, GO, LEFT, RIGHT, TURN.
_SIGN_GLYPHS = ((262912, 393984, 983036, 851966, 786432, 1851376, 1867760, 3956784, 3964912, 7110640, 7077888, 917502, 917502, 884742, 802800, 819192, 787200, 787200, 787200, 787200, 790272, 790272, 0, 0), (0, 525056, 1835776, 918272, 393984, 768, 768, 768, 8258556, 918524, 393984, 393984, 393984, 393984, 393984, 393984, 443136, 508672, 492288, 983808, 950270, 262144, 0, 0), (0, 0, 6144, 6144, 4194300, 4194300, 14336, 14336, 524256, 393312, 393312, 524256, 524256, 393312, 524256, 524256, 393312, 524256, 524256, 393312, 3539062, 8388606, 0, 0), (262144, 393216, 925692, 794616, 1572864, 3670016, 7471104, 2293760, 409598, 933886, 786528, 1835104, 3932256, 8126560, 2883680, 786528, 786528, 786528, 786528, 786528, 787424, 787392, 262400, 0), (0, 0, 28672, 28672, 24576, 2097148, 4194300, 24576, 49152, 49152, 49152, 98304, 131064, 262136, 460288, 394752, 919040, 1836544, 3671552, 7341568, 2098688, 524286, 524286, 0), (0, 14336, 12288, 12288, 28672, 8388604, 4194300, 24576, 49152, 49152, 98304, 262128, 262128, 458800, 983088, 2031664, 8060976, 7536688, 196656, 262128, 262128, 196656, 65584, 0), (0, 393600, 917888, 787200, 8380412, 8380412, 1573632, 1704704, 3358716, 3358718, 7538176, 8373760, 3345920, 200696, 196664, 508016, 8372320, 7539904, 200576, 197568, 196832, 196720, 0, 0), (0, 0, 768, 1536, 8184, 4136952, 3348504, 3349272, 3349400, 3348760, 3348728, 3348720, 3348480, 3350524, 3350524, 4128780, 4128780, 3375084, 3178476, 2097164, 12, 124, 112, 0), (262400, 394112, 787200, 1046526, 2095102, 3771488, 7441520, 6391856, 6144, 6144, 1048560, 1048560, 792624, 792624, 1048560, 1048560, 792624, 792624, 793648, 1048560, 786480, 786480, 0, 0), (768, 918272, 918276, 787452, 787200, 918272, 8372216, 8372216, 798744, 802808, 1032184, 1028120, 8269848, 8142840, 787328, 787200, 851966, 851966, 787200, 787200, 3932928, 3670784, 256, 0), (0, 1792, 460288, 230912, 124416, 26112, 1536, 1836544, 2033152, 493056, 67072, 1536, 8388606, 8388606, 3072, 6144, 15232, 29632, 57584, 245816, 2031644, 3932172, 0, 0), (0, 399360, 399376, 1048560, 1579008, 530432, 8388604, 0, 524256, 524256, 393248, 524256, 524256, 4188156, 4188156, 26112, 2091000, 2091000, 26112, 4188158, 3171844, 26112, 0, 0))
_SIGN_LABELS = {1:(0,),2:(1,),3:(2,3),4:(4,6),5:(5,6),6:(7,8),7:(9,10),8:(11,4,3),9:(11,5,3)}

def draw_sign_label(img, sign):
    # Draw only AFTER recognition/UART; the label never enters detection pixels.
    img.draw_rectangle((0,34,116,32), color=(0,0,0), fill=True)
    glyph_ids = _SIGN_LABELS.get(sign)
    if glyph_ids is None:
        img.draw_string(8,42,'SIGN: NONE',color=(180,180,180))
        return
    for index, glyph_id in enumerate(glyph_ids):
        x0, y0 = 8+index*28, 38
        for y, bits in enumerate(_SIGN_GLYPHS[glyph_id]):
            x = 0
            while x < 24:
                if not (bits & (1 << (23-x))):
                    x += 1
                    continue
                start = x
                while x+1 < 24 and (bits & (1 << (22-x))):
                    x += 1
                img.draw_line(x0+start,y0+y,x0+x,y0+y,color=(255,255,0))
                x += 1

def configure_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.set_hmirror(cfg.HMIRROR)
    sensor.set_vflip(cfg.VFLIP)
    # Let the sensor adapt before freezing colour balance. Keep gain/exposure
    # automatic on this dim indoor track; do not freeze a dark startup gain.
    sensor.set_auto_gain(True)
    sensor.set_auto_whitebal(True)
    sensor.set_auto_exposure(True)
    for name, value in (("set_brightness", cfg.CAMERA_BRIGHTNESS),
                        ("set_contrast", cfg.CAMERA_CONTRAST)):
        try:
            if getattr(sensor, name)(value) is False:
                print("CAMERA SETTING REJECTED:", name)
        except Exception as e:
            print("CAMERA SETTING UNSUPPORTED:", name, e)
    sensor.skip_frames(time=cfg.CAMERA_WARMUP_MS)
    sensor.set_auto_whitebal(False)
    # Exposure is left automatic initially; freeze it if moving digits/LEDs blur.
    if cfg.SHOW_LCD:
        lcd.init()

def lights(img):
    flags = 0
    for threshold, flag in ((cfg.RED, RED), (cfg.GREEN, GREEN)):
        blobs = img.find_blobs([threshold], roi=cfg.LIGHT_ROI,
                              pixels_threshold=cfg.LIGHT_MIN_PIXELS,
                              area_threshold=cfg.LIGHT_MIN_AREA, merge=True)
        if any(b.pixels() >= cfg.LIGHT_MIN_PIXELS for b in blobs):
            flags |= flag
    return flags

last_lane = None
lane_band_hits = ()
scene_light = 0
_dark_frames = 0
_manual_boost = False
_boost_supported = True

def adapt_dark_scene():
    global _dark_frames, _manual_boost, _boost_supported
    if not _boost_supported:
        return
    _dark_frames = _dark_frames+1 if scene_light < cfg.DARK_L_LEVEL else 0
    try:
        if not _manual_boost and _dark_frames >= cfg.DARK_CONFIRM_FRAMES:
            sensor.set_auto_exposure(False, exposure_us=cfg.DARK_EXPOSURE_US)
            sensor.set_auto_gain(False, gain_db=cfg.DARK_GAIN_DB)
            _manual_boost = True
        elif _manual_boost and scene_light > cfg.BRIGHT_L_LEVEL:
            sensor.set_auto_exposure(True)
            sensor.set_auto_gain(True)
            _manual_boost = False
            _dark_frames = 0
    except Exception as e:
        # Keep optional sensor features from disabling vision altogether.
        _boost_supported = False
        print('DARK BOOST UNSUPPORTED:', e)
        try:
            sensor.set_auto_exposure(True)
            sensor.set_auto_gain(True)
        except Exception:
            pass


def lane_edges(img, roi):
    x, y, width, height = roi
    center_row = y + height//2
    rows = (y + height//4, center_row, y + height*3//4)
    samples = [[gray(img.get_pixel(px, py)) for px in range(x, x+width)]
               for py in rows]
    row = samples[1]
    profile = [(a+b+c)//3 for a,b,c in zip(*samples)]
    # Measure the continuous dark run on one row. Averaging three rows
    # can make a thin diagonal tile seam look wider than it really is.
    min_width = 4 if center_row < 72 else 5
    prefix = [0]
    for value in profile:
        prefix.append(prefix[-1]+value)
    peaks = []
    for col in range(9, width-9):
        left = (prefix[col-5]-prefix[col-9])//4
        right = (prefix[col+10]-prefix[col+6])//4
        ink = (prefix[col+3]-prefix[col-2])//5
        contrast = min(left, right)-ink
        if contrast>=max(18, cfg.LANE_MIN_SIDE_CONTRAST):
            peaks.append((contrast,col+x))
    edges = []
    for contrast,px in sorted(peaks,reverse=True):
        col = px-x
        left_floor = sum(row[col-9:col-5])//4
        right_floor = sum(row[col+6:col+10])//4
        floor = min(left_floor,right_floor)
        darkest = min(range(col-3,col+4),key=lambda i:row[i])
        if floor-row[darkest]<18:
            continue
        threshold = (floor+row[darkest])//2
        left = right = darkest
        while left>0 and row[left-1]<=threshold and right-left<20:
            left -= 1
        while right+1<width and row[right+1]<=threshold and right-left<20:
            right += 1
        tape_width = right-left+1
        if not min_width<=tape_width<=18 or left==0 or right==width-1:
            continue
        center = x+(left+right)//2
        if all(abs(center-cx)>10 for cx,_,_ in edges):
            edges.append((center,contrast,tape_width))
        if len(edges)>=10:
            break
    return edges


def fit_edge_tracks(bands, expected):
    # Each candidate pair proposes two straight boundaries. Require evidence
    # in at least three image bands before using that geometry for steering.
    best_score, best = -1e9, None
    for index, (y0, pairs0) in enumerate(bands):
        for y1, pairs1 in bands[index+1:]:
            span = y1-y0
            if span<28:
                continue
            for l0,r0,_ in pairs0:
                for l1,r1,_ in pairs1:
                    left_step, right_step = (l1-l0)/span, (r1-r0)/span
                    spread = right_step-left_step
                    if not (0.65<=spread<=2.8 and left_step<=-0.28 and right_step>=0.28):
                        continue
                    hits, quality = [], 0
                    for y,pairs in bands:
                        left = l0+left_step*(y-y0)
                        right = r0+right_step*(y-y0)
                        closest, residual = None, 15
                        for l,r,contrast in pairs:
                            drift = abs(l-left)+abs(r-right)
                            if drift<residual:
                                closest,residual=(l,r,contrast),drift
                        if closest:
                            hits.append((y,closest[0],closest[1]))
                            quality += min(closest[2],65)*0.15-residual
                    if len(hits)<3 or hits[-1][0]-hits[0][0]<28 or hits[-1][0]<78:
                        continue
                    y_far,y_near=cfg.LANE_REFERENCE_Y
                    middle_step=(left_step+right_step)/2
                    far=(l0+r0)/2+middle_step*(y_far-y0)
                    near=(l0+r0)/2+middle_step*(y_near-y0)
                    if not (0<=far<320 and 0<=near<320):
                        continue
                    near_width = r0-l0+spread*(y_near-y0)
                    if not 200<=near_width<=310:
                        continue
                    score = (len(hits)*22+quality-abs(near_width-244)*0.14
                             -(abs(far-expected[0])+abs(near-expected[1]))*0.12)
                    if score>best_score:
                        best_score,best=score,(far,near,hits)
    if best is None:
        return None
    # Refit the centre using all agreeing bands, keeping the output reference
    # rows fixed even when the set of visible bands changes.
    _,_,hits=best
    count=len(hits)
    mean_y=sum(y for y,_,_ in hits)/count
    mean_x=sum((l+r)/2 for _,l,r in hits)/count
    slope=sum((y-mean_y)*((l+r)/2-mean_x) for y,l,r in hits)/sum((y-mean_y)**2 for y,_,_ in hits)
    far,near=(mean_x+slope*(y-mean_y) for y in cfg.LANE_REFERENCE_Y)
    return (far,near,hits) if 0<=far<320 and 0<=near<320 else None


def single_edge(bands):
    # Trace the same tape across scan bands before interpreting its slope.
    best = None
    ambiguous = False
    for index, (y0, edges0) in enumerate(bands):
        for y1, edges1 in bands[index+1:]:
            if y1-y0 < 30:
                continue
            for x0, _, _ in edges0:
                for x1, _, _ in edges1:
                    slope = (x1-x0)/(y1-y0)
                    if not 0.28 <= abs(slope) <= 2.8:
                        continue
                    hits = []
                    for y, edges in bands:
                        predicted_x = x0+slope*(y-y0)
                        if any(abs(x-predicted_x) <= 5 for x, _, _ in edges):
                            hits.append(y)
                    if len(hits) < 3 or hits[-1]-hits[0] < 30 or hits[-1] < 87:
                        continue
                    side = LINE_LEFT if slope < 0 else LINE_RIGHT
                    near_x = x0+slope*(cfg.LANE_REFERENCE_Y[1]-y0)
                    if best is None or len(hits) > best[0]:
                        best = (len(hits), side, near_x)
                        ambiguous = False
                    elif len(hits) == best[0] and (side != best[1] or abs(near_x-best[2]) > 14):
                        ambiguous = True
    return best[1] if best and not ambiguous else 0


def adaptive_lane(img, expected):
    bands=[]
    candidates=[]
    for roi in cfg.LANE_ROIS:
        y=roi[1]+roi[3]//2
        edges=lane_edges(img,roi)[:6]
        candidates.append((y,edges))
        pairs=[(l,r,min(lc,rc)) for l,lc,lw in edges for r,rc,rw in edges
               if 100<=r-l<=295 and max(lw,rw)<=2*min(lw,rw)]
        pairs.sort(key=lambda pair:pair[2],reverse=True)
        bands.append((y,pairs[:6]))
    double = fit_edge_tracks(bands,expected)
    return double, 0 if double else single_edge(candidates)


def lane_candidates(img, roi, expected_x):
    x, _, width, _ = roi
    hist = img.get_histogram(roi=roi)
    light = hist.get_percentile(0.70).l_value()
    shade = hist.get_percentile(0.30).l_value()
    backgrounds = [light]
    if light - shade >= 2 * cfg.LANE_MIN_L_GAP:
        backgrounds.append(shade)
    candidates = []
    for background in backgrounds:
        if background < cfg.LANE_MIN_L_GAP:
            continue
        black = (0, background - cfg.LANE_MIN_L_GAP, -128, 127, -128, 127)
        blobs = img.find_blobs([black], roi=roi, pixels_threshold=cfg.LANE_MIN_PIXELS,
                               area_threshold=cfg.LANE_MIN_PIXELS, merge=False)
        blobs = [b for b in blobs if 3 <= b.w() <= cfg.LANE_MAX_BLOB_WIDTH and b.h() >= 6]
        blobs.sort(key=lambda b: abs(b.cx() - expected_x))
        for b in blobs[:6]:
            cx, cy = b.cx(), b.cy()
            left, right = b.x() - 4, b.x() + b.w() + 3
            if left < x or right >= x + width:
                continue
            dark = gray(img.get_pixel(cx, cy))
            contrast = min(gray(img.get_pixel(left, cy)), gray(img.get_pixel(right, cy))) - dark
            if contrast >= cfg.LANE_MIN_SIDE_CONTRAST:
                candidates.append((cx, b.pixels(), contrast))
    candidates.sort(key=lambda c: abs(c[0] - expected_x) - 0.5 * c[2])
    return candidates[:6]


def lane(img):
    global last_lane, lane_band_hits
    expected = last_lane or cfg.LANE_CENTER_X
    lane_band_hits=()
    area=0
    if cfg.LANE_MODE == 'two_edges':
        result,side=adaptive_lane(img,expected)
        if result is None:
            last_lane=None
            return side,0,0,160,0
        far_x,near_x,lane_band_hits=result
    else:
        far,near=[lane_candidates(img,roi,x) for roi,x in zip(cfg.LANE_ROIS,expected)]
        pairs=[(f,n) for f in far for n in near if abs(f[0]-n[0])<=cfg.LANE_PAIR_MAX_DX]
        if not pairs:
            last_lane=None
            return 0,0,0,160,0
        f,n=min(pairs,key=lambda p: abs(p[0][0]-expected[0])+abs(p[1][0]-expected[1])
                +0.4*abs(p[0][0]-p[1][0])-0.5*(p[0][2]+p[1][2]))
        far_x,near_x,area=f[0],n[0],f[1]+n[1]
    if last_lane is not None:
        alpha = cfg.LANE_SMOOTH_NEW
        far_x = expected[0] + alpha * (far_x - expected[0])
        near_x = expected[1] + alpha * (near_x - expected[1])
    last_lane = (far_x, near_x)
    offset = near_x - cfg.LANE_CENTER_X[1]
    slope = (far_x - cfg.LANE_CENTER_X[0]) - offset
    error = 0 if abs(offset) <= cfg.LANE_DEADBAND_PX else int(offset * 1000 / 160)
    heading = 0 if abs(slope) <= cfg.LANE_DEADBAND_PX else int(slope * 1000 / 160)
    return LINE, error, heading, int(near_x), area


def signs(img):
    global scene_light
    # Relative darkness recovers outlines that merge with the entire dark image
    # under the old fixed LAB L=65 threshold.
    light = img.get_histogram(roi=cfg.SIGN_ROI).get_percentile(0.70).l_value()
    scene_light = int(light)
    adaptive = int(max(2, min(65, int(light)*0.65, int(light)-cfg.SIGN_ADAPTIVE_GAP)))
    thresholds = [(0, adaptive, -128, 127, -128, 127)]
    if abs(adaptive-cfg.SIGN_BLACK[1]) > 12:
        thresholds.append(cfg.SIGN_BLACK)
    blobs = []
    for threshold in thresholds:
        for b in img.find_blobs([threshold], roi=cfg.SIGN_ROI,
                               pixels_threshold=cfg.SIGN_MIN_PIXELS,
                               area_threshold=cfg.SIGN_MIN_SIDE**2, merge=False):
            if not any(abs(b.x()-old.x())<=3 and abs(b.y()-old.y())<=3 and
                       abs(b.w()-old.w())<=5 and abs(b.h()-old.h())<=5 for old in blobs):
                blobs.append(b)
    candidates = [b for b in blobs if cfg.SIGN_MIN_SIDE <= b.w() <= cfg.SIGN_MAX_SIDE
                  and cfg.SIGN_MIN_SIDE <= b.h() <= cfg.SIGN_MAX_SIDE
                  and 0.6 < b.w()/b.h() < 1.65
                  and b.x() > cfg.SIGN_ROI[0] and b.y() > cfg.SIGN_ROI[1]
                  and b.x()+b.w() < cfg.SIGN_ROI[0]+cfg.SIGN_ROI[2]
                  and b.y()+b.h() < cfg.SIGN_ROI[1]+cfg.SIGN_ROI[3]]
    candidates.sort(key=lambda b: b.w()*b.h(), reverse=True)
    best_sign, best_score, best_rect = 0, 0.0, None
    for b in candidates[:cfg.SIGN_MAX_CANDIDATES]:
        rect = b.rect()
        feature = extract(img.get_pixel, rect, cfg.GRID, cfg.MIN_CONTRAST)
        sign, score, margin = classify(feature, TEMPLATES, cfg.GRID,
                                      cfg.SIGN_THRESHOLD, cfg.SIGN_MARGIN)
        # If several signs are visible, STOP has first priority, then YIELD.
        priority = {0:0, 1:6, 2:5, 3:1, 4:2, 5:2, 6:2, 7:2, 8:2, 9:2}
        if sign and (priority[sign] > priority[best_sign] or
                     (priority[sign] == priority[best_sign] and score > best_score)):
            best_sign, best_score, best_rect = sign, score, rect
    return best_sign, int(best_score*100), best_rect

def run():
    global last_lane
    configure_camera()
    fm.register(cfg.UART_RX_PIN, fm.fpioa.UART1_RX, force=True)
    fm.register(cfg.UART_TX_PIN, fm.fpioa.UART1_TX, force=True)
    uart = UART(UART.UART1, cfg.UART_BAUD)
    seq = 0
    raw_last, repeats, stable, stable_score = 0, 0, 0, 0
    stable_at = debug_at = time.ticks_ms()
    while True:
        start = time.ticks_ms()
        try:
            img = sensor.snapshot()
            flags = CAMERA_OK | lights(img)
            # Send a red observation before expensive sign work. Never send a
            # synthetic green/clear packet while a frame has not been analysed.
            if flags & RED:
                uart.write(encode(seq, flags, sign=stable, score=stable_score))
                seq = (seq+1) & 65535
            raw, score, rect = signs(img)
            now = time.ticks_ms()
            repeats = repeats+1 if raw and raw == raw_last else (1 if raw else 0)
            raw_last = raw
            if raw and (raw == 1 or repeats >= cfg.SIGN_CONFIRM_FRAMES):
                stable, stable_score, stable_at = raw, score, now
            elif time.ticks_diff(now, stable_at) >= cfg.SIGN_HOLD_MS:
                stable, stable_score = 0, 0
            # Report an accepted sign before optional lane work / LCD refresh.
            # No two-frame confirmation or stale sign hold in immediate mode.
            sign_ms = time.ticks_diff(now,start)
            if stable and sign_ms <= cfg.FRAME_MAX_PROCESS_MS:
                uart.write(encode(seq, flags, sign=stable, score=stable_score))
                seq = (seq+1) & 65535
            lane_flags, error, heading, cx, area = lane(img)
            valid = bool(lane_flags & LINE)
            now = time.ticks_ms()
            flags |= lane_flags | LINE_SAMPLE
            if time.ticks_diff(now,start) > cfg.FRAME_MAX_PROCESS_MS:
                flags &= ~CAMERA_OK
                last_lane = None
                print('SLOW FRAME: tune candidates / grid / ROIs before driving')
            uart.write(encode(seq, flags, error, heading, stable, stable_score, cx, area))
            seq = (seq+1) & 65535
            adapt_dark_scene()
            if cfg.SHOW_LCD:
                if rect:
                    img.draw_rectangle(rect, color=(255,255,0))
                for roi in cfg.LANE_ROIS:
                    img.draw_rectangle(roi, color=(0,0,255))
                if valid and cfg.LANE_MODE == 'two_edges':
                    for y,left,right in lane_band_hits:
                        img.draw_cross(left,y,color=(255,255,0))
                        img.draw_cross(right,y,color=(255,255,0))
                elif valid and last_lane is not None:
                    for point, roi in zip(last_lane, cfg.LANE_ROIS):
                        img.draw_cross(int(point), roi[1] + roi[3] // 2, color=(255,255,0))
                img.draw_string(0,0,'S:%d Q:%d L:%d R:%d G:%d' %
                                (stable,stable_score,valid,bool(flags&RED),bool(flags&GREEN)),color=(255,255,255))
                lane_label = {LINE:'2', LINE_LEFT:'L', LINE_RIGHT:'R'}.get(lane_flags, '-')
                img.draw_string(0,16,'C:%d ms:%d B:%d LN:%s' % (bool(flags&CAMERA_OK),time.ticks_diff(now,start),scene_light,lane_label),color=(255,255,255))
                draw_sign_label(img, stable)
                lcd.display(img)
            if time.ticks_diff(now, debug_at) >= cfg.DEBUG_PERIOD_MS:
                debug_at = now
                print('seq=%d sign=%d score=%d err=%d flags=%d ms=%d' %
                      (seq,stable,stable_score,error,flags,time.ticks_diff(time.ticks_ms(),start)))
        except Exception as e:
            # A new, explicitly invalid frame stops the car; no stale detection
            # is refreshed by a timer while image processing has failed.
            last_lane = None
            uart.write(encode(seq,0))
            seq = (seq+1) & 65535
            print('VISION ERROR:',e)
            time.sleep_ms(50)
        delay = cfg.FRAME_PERIOD_MS-time.ticks_diff(time.ticks_ms(),start)
        if delay > 0:
            time.sleep_ms(delay)

if __name__ == '__main__':
    run()
