"""Pure Python feature extractor shared by K210 and desktop validation.
Templates describe the exact five supplied black/white printed signs.
Not general Chinese OCR; reject uncertain / low-contrast observations.
"""
def gray(pixel):
    if isinstance(pixel, int):
        return pixel
    return (pixel[0] * 77 + pixel[1] * 150 + pixel[2] * 29) >> 8

def extract(get_pixel, rect, grid=24, min_contrast=35):
    x, y, w, h = rect
    values = []
    hist = [0] * 256
    for row in range(grid):
        py = y + min(h - 1, ((2 * row + 1) * h) // (2 * grid))
        for col in range(grid):
            px = x + min(w - 1, ((2 * col + 1) * w) // (2 * grid))
            v = gray(get_pixel(px, py))
            values.append(v)
            hist[v] += 1
    # Percentile contrast rejects blank paper and tiny low-contrast fragments.
    count, lo, hi = 0, None, 255
    n = grid * grid
    for v in range(256):
        count += hist[v]
        if lo is None and count >= n // 10:
            lo = v
        if count >= n * 9 // 10:
            hi = v
            break
    if hi - lo < min_contrast:
        return None
    # Otsu threshold handles grey toner and uneven ambient exposure better than
    # a hard-coded RGB threshold inside the sign.
    total = sum(v * hist[v] for v in range(256))
    wb, sb, best, threshold = 0, 0, -1, (lo + hi) // 2
    for v in range(256):
        wb += hist[v]
        sb += v * hist[v]
        wf = n - wb
        if wb and wf:
            d = sb / wb - (total - sb) / wf
            variance = wb * wf * d * d
            if variance > best:
                best, threshold = variance, v
    return bytes(1 if v <= threshold else 0 for v in values)

# Packed, weighted Hamming scores: avoids per-pixel division on the K210.
_POP = bytes(sum((v >> b) & 1 for b in range(8)) for v in range(256))
_cache_templates = None
_cache_grid = 0
_cache_rows = None
_cache_center = None

def _pack(feature):
    out = bytearray((len(feature) + 7) // 8)
    for i, value in enumerate(feature):
        if value:
            out[i >> 3] |= 1 << (i & 7)
    return out

def _prepare(templates, grid):
    global _cache_templates, _cache_grid, _cache_rows, _cache_center
    if _cache_templates is templates and _cache_grid == grid:
        return
    center = _pack([grid//5 <= i//grid < grid*4//5 and
                    grid//5 <= i%grid < grid*4//5 for i in range(grid*grid)])
    rows = []
    for sign, template in templates:
        packed = _pack(template)
        ones = sum(_POP[v] + _POP[v & c] for v, c in zip(packed, center))
        total = grid*grid + sum(_POP[c] for c in center)
        rows.append((sign, packed, total-ones, ones))
    _cache_templates, _cache_grid = templates, grid
    _cache_rows, _cache_center = rows, center

def _score(packed, template, zeros, ones, center):
    if not zeros or not ones:
        return 0.0
    wrong0 = wrong1 = 0
    for a, b, c in zip(packed, template, center):
        diff = a ^ b
        d1 = diff & b
        d0 = diff ^ d1
        wrong0 += _POP[d0] + _POP[d0 & c]
        wrong1 += _POP[d1] + _POP[d1 & c]
    return 1.0 - 0.5*(wrong0/zeros + wrong1/ones)

def similarity(feature, template, grid=24):
    templates = [(0, template)]
    _prepare(templates, grid)
    _, bits, zeros, ones = _cache_rows[0]
    return _score(_pack(feature), bits, zeros, ones, _cache_center)

def classify(feature, templates, grid=24, threshold=0.74, margin=0.035):
    if feature is None or len(feature) != grid*grid:
        return 0, 0.0, 0.0
    _prepare(templates, grid)
    scores = {}
    # One grid cell of translation tolerance for slightly loose / blurred boxes.
    for dx, dy in ((0,0),(-1,0),(1,0),(0,-1),(0,1)):
        if dx or dy:
            shifted = bytearray(grid*grid)
            for y in range(grid):
                sy = y + dy
                if 0 <= sy < grid:
                    for x in range(grid):
                        sx = x + dx
                        if 0 <= sx < grid:
                            shifted[y*grid+x] = feature[sy*grid+sx]
            packed = _pack(shifted)
        else:
            packed = _pack(feature)
        for sign, bits, zeros, ones in _cache_rows:
            value = _score(packed, bits, zeros, ones, _cache_center)
            scores[sign] = max(scores.get(sign, 0.0), value)
    ranked = sorted(scores.items(), key=lambda item:item[1], reverse=True)
    if not ranked:
        return 0, 0.0, 0.0
    sign, best = ranked[0]
    gap = best - (ranked[1][1] if len(ranked)>1 else 0.0)
    return (sign if best >= threshold and gap >= margin else 0), best, gap
