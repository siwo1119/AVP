"""
비대칭 3-홀 캘리브레이션 보드의 기하 모델.

보드 좌표계: 원점 = 판 앞면 중심, X 오른쪽, Y 아래, Z 앞면 법선(센서 방향), 단위 m.
이 모듈은 전 단계(카메라 PnP / LiDAR 템플릿 정합 / 검증)에서 공통으로 쓰인다.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class Hole:
    name: str
    center: np.ndarray  # (2,) 보드 평면 [x, y]


@dataclass(frozen=True)
class Marker:
    id: int
    center: np.ndarray  # (2,)
    size: float         # 한 변 [m] (마커마다 다를 수 있다)


class Board:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        p = cfg["plate"]
        self.width = float(p["width"])
        self.height = float(p["height"])
        self.thickness = float(p.get("thickness", 0.0))

        h = cfg["holes"]
        self.hole_radius = float(h["radius"])
        self.holes = [
            Hole(it["name"], np.asarray(it["center"], dtype=float)) for it in h["items"]
        ]
        self.holes_measured = bool(h.get("measured", False))

        m = cfg["markers"]
        self.marker_type = m["type"]
        self.marker_dict = m.get("dictionary")
        self.marker_size = float(m["size"])          # 기본값
        self.markers = [
            Marker(int(it["id"]), np.asarray(it["center"], dtype=float),
                   float(it.get("size", m["size"])))
            for it in m["items"]
        ]
        self.markers_measured = bool(m.get("measured", False))

        self.checks = cfg.get("checks", {})

    # ------------------------------------------------------------------ IO
    @classmethod
    def load(cls, path: str | Path) -> "Board":
        with open(path, "r") as f:
            return cls(yaml.safe_load(f))

    # -------------------------------------------------------- camera side
    def marker_object_points(self) -> dict[int, np.ndarray]:
        """마커 id -> (4,3) 코너. 순서는 cv2.aruco.detectMarkers 와 동일:
        top-left, top-right, bottom-right, bottom-left (Y가 아래이므로 시계방향)."""
        out = {}
        for mk in self.markers:
            s = mk.size / 2.0
            cx, cy = mk.center
            out[mk.id] = np.array(
                [
                    [cx - s, cy - s, 0.0],
                    [cx + s, cy - s, 0.0],
                    [cx + s, cy + s, 0.0],
                    [cx - s, cy + s, 0.0],
                ],
                dtype=np.float64,
            )
        return out

    def hole_centers_3d(self) -> np.ndarray:
        """(3,3) 구멍 중심. items 순서 = [top, bottom_left, bottom_right]."""
        return np.array([[h.center[0], h.center[1], 0.0] for h in self.holes])

    def hole_names(self) -> list[str]:
        return [h.name for h in self.holes]

    def plate_corners_3d(self) -> np.ndarray:
        """(4,3) 판 외곽 코너 (TL, TR, BR, BL)."""
        w, h = self.width / 2.0, self.height / 2.0
        return np.array(
            [[-w, -h, 0.0], [w, -h, 0.0], [w, h, 0.0], [-w, h, 0.0]]
        )

    # --------------------------------------------------- lidar / template
    def inside_plate(self, uv: np.ndarray) -> np.ndarray:
        """(N,2) 보드평면 좌표 -> 판 영역 내부 여부 (구멍 무시)."""
        return (np.abs(uv[:, 0]) <= self.width / 2.0) & (
            np.abs(uv[:, 1]) <= self.height / 2.0
        )

    def inside_any_hole(self, uv: np.ndarray) -> np.ndarray:
        """(N,2) -> 세 구멍 중 하나라도 내부면 True."""
        out = np.zeros(len(uv), dtype=bool)
        for h in self.holes:
            d2 = np.sum((uv - h.center) ** 2, axis=1)
            out |= d2 <= self.hole_radius**2
        return out

    def is_solid(self, uv: np.ndarray) -> np.ndarray:
        """레이저가 되돌아와야 하는 영역 = 판 내부이면서 구멍 밖."""
        return self.inside_plate(uv) & ~self.inside_any_hole(uv)

    def signed_hole_distance(self, uv: np.ndarray) -> np.ndarray:
        """가장 가까운 구멍 경계까지의 부호거리(내부 음수). 템플릿 정합 비용에 사용."""
        d = np.full(len(uv), np.inf)
        for h in self.holes:
            d = np.minimum(d, np.linalg.norm(uv - h.center, axis=1) - self.hole_radius)
        return d

    def chord_half_length(self, dv: np.ndarray) -> np.ndarray:
        """구멍 중심에서 수직으로 dv 떨어진 링이 만드는 현(chord)의 절반 길이.
        VLP-16 에서 수직 위치를 정밀 추정하는 핵심 관계식 (docs 참조)."""
        inside = np.abs(dv) < self.hole_radius
        out = np.zeros_like(np.asarray(dv, dtype=float))
        out[inside] = np.sqrt(self.hole_radius**2 - np.asarray(dv)[inside] ** 2)
        return out

    # ------------------------------------------------------------ checks
    def validate(self) -> list[str]:
        """기하 정합성 검사. 문제 문자열 리스트 반환 (빈 리스트 = 통과)."""
        errs: list[str] = []
        w, h = self.width / 2.0, self.height / 2.0
        r = self.hole_radius
        c_edge = float(self.checks.get("min_hole_edge_clearance", 0.0))
        c_hh = float(self.checks.get("min_hole_hole_clearance", 0.0))
        c_qz = float(self.checks.get("min_marker_quiet_zone", 0.0))

        if len(self.holes) != 3:
            errs.append(f"구멍이 3개가 아님: {len(self.holes)}개")

        for hole in self.holes:
            cx, cy = hole.center
            clr = min(w - abs(cx), h - abs(cy)) - r
            if clr < c_edge:
                errs.append(
                    f"구멍 '{hole.name}' 가장자리 간격 {clr*1000:.0f}mm "
                    f"< 최소 {c_edge*1000:.0f}mm"
                )

        for i in range(len(self.holes)):
            for j in range(i + 1, len(self.holes)):
                gap = (
                    np.linalg.norm(self.holes[i].center - self.holes[j].center) - 2 * r
                )
                if gap < c_hh:
                    errs.append(
                        f"구멍 '{self.holes[i].name}'-'{self.holes[j].name}' 간격 "
                        f"{gap*1000:.0f}mm < 최소 {c_hh*1000:.0f}mm"
                    )

        for mk in self.markers:
            s = mk.size / 2.0
            cx, cy = mk.center
            if abs(cx) + s > w - c_qz or abs(cy) + s > h - c_qz:
                errs.append(f"마커 {mk.id} 가 판 밖으로 나가거나 여백 부족")
            for hole in self.holes:
                # 마커 사각형과 구멍 원의 최소거리
                dx = max(0.0, abs(cx - hole.center[0]) - s)
                dy = max(0.0, abs(cy - hole.center[1]) - s)
                if np.hypot(dx, dy) - r < c_qz:
                    errs.append(f"마커 {mk.id} 가 구멍 '{hole.name}' 와 너무 가까움")

        # 비대칭성: 세 구멍이 일직선이면 면내 자세가 1-DOF 모호해진다
        pts = np.array([h.center for h in self.holes])
        area = 0.5 * abs(
            np.cross(pts[1] - pts[0], pts[2] - pts[0])
        )
        if area < 1e-3:
            errs.append(f"세 구멍이 거의 일직선 (삼각형 면적 {area*1e4:.1f}cm^2)")

        # 180도 회전 비대칭성: 중심 기준 점대칭이면 모호성이 남는다
        rot = -pts
        matched = 0
        for p in rot:
            if np.min(np.linalg.norm(pts - p, axis=1)) < 0.005:
                matched += 1
        if matched == len(pts):
            errs.append("구멍 배치가 180도 회전 대칭 -> 면내 모호성 제거 불가")

        return errs

    def summary(self) -> str:
        pts = np.array([h.center for h in self.holes])
        area = 0.5 * abs(np.cross(pts[1] - pts[0], pts[2] - pts[0]))
        lines = [
            f"판          : {self.width*100:.1f} x {self.height*100:.1f} cm "
            f"(면적 {self.width*self.height:.3f} m^2)",
            f"구멍        : {len(self.holes)}개, 지름 {self.hole_radius*2000:.0f} mm"
            f"  [{'실측' if self.holes_measured else '제안값 - 실측 필요'}]",
        ]
        for h in self.holes:
            lines.append(
                f"  - {h.name:<13} ({h.center[0]*1000:+7.1f}, {h.center[1]*1000:+7.1f}) mm"
            )
        lines.append(f"  삼각형 면적 : {area*1e4:.1f} cm^2 (클수록 면내 자세가 안정)")
        lines.append(
            f"마커        : {self.marker_type} {self.marker_dict}, "
            f"평균 {np.mean([m.size for m in self.markers])*1000:.1f} mm"
            f"  [{'실측' if self.markers_measured else '제안값 - 실측 필요'}]"
        )
        for m in self.markers:
            lines.append(
                f"  - id {m.id:<8} ({m.center[0]*1000:+7.1f}, {m.center[1]*1000:+7.1f}) mm"
                f"  변 {m.size*1000:.1f} mm"
            )
        return "\n".join(lines)


def load_board(path: str | Path = "config/board.yaml") -> Board:
    return Board.load(path)
