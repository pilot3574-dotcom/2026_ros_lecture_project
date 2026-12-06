"""[테스트 전용] count_fingers()/각도 계산용 가짜 MediaPipe 랜드마크 생성기."""
import types


def L(x, y, z=0.0):
    return types.SimpleNamespace(x=x, y=y, z=z, visibility=0.99, presence=0.99)


def make_hand(fingers):
    """count_fingers() 가 정확히 `fingers` 를 돌려주는 손 모양.
    1=검지, 2=검지+중지, 3=검지+중지+약지, 4=엄지 제외 4개, 5=모두, 0=주먹."""
    lm = [L(0.5, 0.5) for _ in range(21)]
    lm[0] = L(0.52, 0.85)                       # 손목
    mcp = {5: 0.45, 9: 0.50, 13: 0.55, 17: 0.60}
    for b, x in mcp.items():
        lm[b] = L(x, 0.65)
    thumb_open = fingers == 5
    lm[4] = L(0.28, 0.62) if thumb_open else L(0.46, 0.66)
    lm[3] = L(0.36, 0.66)
    up = {1: [8], 2: [8, 12], 3: [8, 12, 16], 4: [8, 12, 16, 20], 5: [8, 12, 16, 20]}.get(fingers, [])
    for tip, x in ((8, 0.45), (12, 0.50), (16, 0.55), (20, 0.60)):
        lm[tip - 2] = L(x, 0.55)                # PIP
        lm[tip - 1] = L(x, 0.50 if tip in up else 0.60)
        lm[tip] = L(x, 0.45 if tip in up else 0.62)
    return lm


def make_pose(kind, world=False):
    lm = [L(0.5, 0.5) for _ in range(33)]
    if kind == 'down':       # 팔을 아래로 쭉 편 자세 (팔꿈치 굽힘 0°)
        s, e, w = (0.60, 0.30), (0.60, 0.50), (0.60, 0.70)
    elif kind == 'bent':     # 팔꿈치 90° 굽힘
        s, e, w = (0.60, 0.30), (0.60, 0.50), (0.80, 0.50)
    elif kind == 'raised':   # 상완을 옆으로 30° 정도 든 자세
        s, e, w = (0.60, 0.30), (0.70, 0.47), (0.80, 0.64)
    else:
        raise ValueError(kind)
    scale = 1.0 if not world else 1.0
    for idx, p in ((11, s), (13, e), (15, w)):
        lm[idx] = L(p[0] * scale, p[1] * scale, 0.0)
    lm[12] = L(0.40, 0.30)
    lm[14] = L(0.40, 0.50)
    lm[16] = L(0.40, 0.70)
    return lm
