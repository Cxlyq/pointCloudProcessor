#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
根据 extend_data.json 中指定帧的载机 GPS（圆心）与航向角（Course），推算扇形雷达扫描覆盖范围
（默认径向 4km、弦宽 6km），从 Overture Maps 获取覆盖范围内的建筑物轮廓与高度先验，
并在本帧局部雷达坐标系下输出：
  1. 精确轮廓拉伸白模 (.ply)
  2. 外接最小旋转矩形 OBB 包围盒白模 (.ply)
  3. 原始查询结果缓存 (.geojson) 与每栋建筑 GPS/长宽高/朝向汇总 (.json)
"""

import argparse
import bisect
import io
import json
import math
import os
import re
import struct
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed

import numpy as np
import open3d as o3d
import pyarrow.compute as pc
import pyarrow.parquet as pq
import requests
import shapely
from pyproj import Transformer
from scipy.spatial import ConvexHull, cKDTree
from shapely.geometry import Polygon, MultiPolygon, mapping, shape
from shapely.geometry.polygon import orient
from shapely.ops import transform as shapely_transform, unary_union
from shapely.prepared import prep


DEFAULT_RELEASE = "2026-11-18.0"
DEFAULT_DATASET_DIR = "dataset/City/01/dense"
DEFAULT_OUTPUT_DIR = "dataset/result/City/01/dense/overture_frame1"
DEFAULT_CITY_DATASETS = [
    "dataset/City/01/dense",
    "dataset/City/01/sparse",
    "dataset/City/02",
    "dataset/City/03",
]
STAC_URL_TEMPLATE = "https://stac.overturemaps.org/{release}/collections.parquet"


# ---------------------------------------------------------------------------
# 1. 帧元数据解析与局部雷达 <-> WGS-84 坐标转换
# ---------------------------------------------------------------------------

def parse_frame_sort_key(frame_key: str, idx: int):
    """按采集脉冲起止序号严格排序，兼容 R_* 与 *_CH02_* 两种数据集命名。"""
    m = re.search(r"R_(\d+)_(\d+)_(\d+)-(\d+)", frame_key)
    if m:
        return (0, m.group(1), int(m.group(2)), int(m.group(3)), int(m.group(4)), idx)
    m_ch = re.search(r"(\d+)_(\d{4}-\d{2}-\d{2}-\d{2}-\d{2}-\d{2})_CH\d+_(\d+)_(\d+)-(\d+)", frame_key)
    if m_ch:
        return (0, m_ch.group(2), int(m_ch.group(3)), int(m_ch.group(4)), int(m_ch.group(5)), idx)
    return (1, frame_key, 0, 0, 0, idx)


def load_all_frames(dataset_dir: str) -> list[dict]:
    """读取 extend_data.json 并按时间排序提取全部帧的 GPS 与点云路径。"""
    json_path = os.path.join(dataset_dir, "extend_data.json")
    if not os.path.exists(json_path):
        raise FileNotFoundError(f"未找到元数据文件: {json_path}")

    with open(json_path, "r", encoding="utf-8") as f:
        data = json.load(f)
    if not data:
        raise ValueError(f"extend_data.json 为空: {json_path}")

    keys = sorted(
        enumerate(data.keys()),
        key=lambda item: parse_frame_sort_key(item[1], item[0]),
    )
    frames = []
    for frame_index, (_, frame_key) in enumerate(keys):
        entry = data[frame_key]
        gps = entry["gps_info"]
        ply_filename = entry.get("ply_filename", f"{frame_key}.ply")
        ply_path = os.path.join(dataset_dir, ply_filename)
        frames.append({
            "frame_index": frame_index,
            "frame_key": frame_key,
            "ply_filename": ply_filename,
            "ply_path": ply_path,
            "lat": float(gps["Latitude"]),
            "lon": float(gps["Longitude"]),
            "alt": float(gps["Altitude"]),
            "course": float(gps["Course"]),
        })
    return frames


def load_frame_info(dataset_dir: str, frame_index: int) -> dict:
    """读取 extend_data.json 并按时间排序提取指定帧的 GPS 与点云路径。"""
    frames = load_all_frames(dataset_dir)
    if frame_index < 0 or frame_index >= len(frames):
        raise IndexError(f"frame_index={frame_index} 超出范围 [0, {len(frames) - 1}]")
    return frames[frame_index]


def build_fan_sector_local(range_m: float = 4000.0, width_m: float = 6000.0, num_arc_pts: int = 64) -> Polygon:
    """
    在局部雷达坐标系中构建扇形扫描区域（圆心在 (0,0)，+Y 指向航向正前方）。
    half_angle = arcsin((width_m / 2) / range_m)
    """
    ratio = min(1.0, max(0.0, (width_m * 0.5) / range_m))
    half_angle = math.asin(ratio)
    thetas = np.linspace(-half_angle, half_angle, num_arc_pts)
    arc_pts = [(range_m * math.sin(t), range_m * math.cos(t)) for t in thetas]
    coords = [(0.0, 0.0)] + arc_pts + [(0.0, 0.0)]
    return Polygon(coords)


class RadarCoordinateProjector:
    """局部雷达坐标 (x右, y前, z上) <-> WGS-84 经纬度 (lon, lat) 双向转换器。"""

    def __init__(self, lat0: float, lon0: float, course_deg: float):
        self.lat0 = lat0
        self.lon0 = lon0
        self.course_deg = course_deg
        c = math.radians(course_deg)
        self.cos_c = math.cos(c)
        self.sin_c = math.sin(c)

        crs_aeqd = f"+proj=aeqd +lat_0={lat0} +lon_0={lon0} +datum=WGS84 +units=m +no_defs"
        self.aeqd_to_wgs84 = Transformer.from_crs(crs_aeqd, "EPSG:4326", always_xy=True)
        self.wgs84_to_aeqd = Transformer.from_crs("EPSG:4326", crs_aeqd, always_xy=True)

    def local_xy_to_wgs84(self, x, y):
        x_arr = np.asarray(x, dtype=np.float64)
        y_arr = np.asarray(y, dtype=np.float64)
        east = self.cos_c * x_arr + self.sin_c * y_arr
        north = -self.sin_c * x_arr + self.cos_c * y_arr
        lon, lat = self.aeqd_to_wgs84.transform(east, north)
        return lon, lat

    def wgs84_to_local_xy(self, lon, lat, z=None):
        east, north = self.wgs84_to_aeqd.transform(lon, lat)
        east_arr = np.asarray(east, dtype=np.float64)
        north_arr = np.asarray(north, dtype=np.float64)
        x = self.cos_c * east_arr - self.sin_c * north_arr
        y = self.sin_c * east_arr + self.cos_c * north_arr
        if z is not None:
            return x, y, z
        return x, y


# ---------------------------------------------------------------------------
# 2. 基于 HTTP Range 并行预取的 Overture Maps GeoParquet 客户端
# ---------------------------------------------------------------------------

class CachedHttpRangeFile(io.RawIOBase):
    """
    支持预取区间缓存的 seekable HTTP 只读文件对象，用于 PyArrow ParquetFile。
    将远端文件分段缓存到内存，减少小块反复 HTTP 请求开销。
    """

    def __init__(self, url: str, total_size: int, session: requests.Session | None = None):
        super().__init__()
        self.url = url
        self.size = total_size
        self.pos = 0
        self.sess = session or requests.Session()
        # 缓存按起点排序的区间列表，避免重叠线性查找变慢
        self._starts: list[int] = []
        self._ends: list[int] = []
        self._chunks: list[bytes] = []
        self.http_reqs = 0
        self.http_bytes = 0

    def readable(self) -> bool:
        return True

    def seekable(self) -> bool:
        return True

    def seek(self, offset: int, whence: int = io.SEEK_SET) -> int:
        if whence == io.SEEK_SET:
            self.pos = offset
        elif whence == io.SEEK_CUR:
            self.pos += offset
        elif whence == io.SEEK_END:
            self.pos = self.size + offset
        else:
            raise ValueError(f"Unsupported whence: {whence}")
        self.pos = max(0, min(self.pos, self.size))
        return self.pos

    def tell(self) -> int:
        return self.pos

    def _fetch_range(self, start: int, end_inclusive: int, retries: int = 3) -> bytes:
        headers = {"Range": f"bytes={start}-{end_inclusive}"}
        last_err = None
        for attempt in range(retries):
            try:
                resp = self.sess.get(self.url, headers=headers, timeout=60)
                if resp.status_code not in (200, 206):
                    resp.raise_for_status()
                data = resp.content
                self.http_reqs += 1
                self.http_bytes += len(data)
                return data
            except Exception as e:
                last_err = e
                time.sleep(0.8 * (2 ** attempt))
        raise RuntimeError(f"HTTP Range {start}-{end_inclusive} 请求失败: {last_err}")

    def _insert_cached(self, start: int, data: bytes):
        if not data:
            return
        end = start + len(data)
        idx = bisect.bisect_right(self._starts, start)
        self._starts.insert(idx, start)
        self._ends.insert(idx, end)
        self._chunks.insert(idx, data)

    def _lookup_cached(self, start: int, end: int) -> bytes | None:
        """若 [start, end) 完全落在某个已缓存分段内，直接切片返回。"""
        idx = bisect.bisect_right(self._starts, start) - 1
        if idx >= 0 and self._starts[idx] <= start and self._ends[idx] >= end:
            off = start - self._starts[idx]
            return self._chunks[idx][off : off + (end - start)]
        return None

    def _subtract_cached(self, start: int, end: int) -> list[tuple[int, int]]:
        """从 [start, end) 中扣除已经缓存的字节区间，避免跨查询重复下载与重叠缓存。"""
        cur = start
        uncovered: list[tuple[int, int]] = []
        idx = max(0, bisect.bisect_right(self._starts, start) - 1)
        while idx < len(self._starts) and cur < end:
            cs, ce = self._starts[idx], self._ends[idx]
            if ce <= cur:
                idx += 1
                continue
            if cs >= end:
                break
            if cs > cur:
                uncovered.append((cur, cs))
            cur = max(cur, ce)
            idx += 1
        if cur < end:
            uncovered.append((cur, end))
        return uncovered

    def prefetch_spans(self, spans: list[tuple[int, int]], gap_merge: int = 65536,
                       split_size: int = 524288, max_workers: int = 8):
        """合并相邻字节区间并按 split_size 切分，多线程并发预取到本地内存缓存。"""
        if not spans:
            return
        sorted_spans = sorted((max(0, s), min(self.size, e)) for s, e in spans if e > s)
        merged: list[list[int]] = []
        for s, e in sorted_spans:
            if not merged or s - merged[-1][1] > gap_merge:
                merged.append([s, e])
            else:
                merged[-1][1] = max(merged[-1][1], e)

        tasks: list[tuple[int, int]] = []
        for s, e in merged:
            for us, ue in self._subtract_cached(s, e):
                cur = us
                while cur < ue:
                    nxt = min(ue, cur + split_size)
                    tasks.append((cur, nxt))
                    cur = nxt

        if not tasks:
            return

        total_bytes = sum(e - s for s, e in tasks)
        print(f"    并发下载 {len(tasks)} 个 Parquet 字节分片（共 {total_bytes / 1e6:.2f} MB，并发={max_workers}）...")

        def worker(seg: tuple[int, int]) -> tuple[int, bytes]:
            s, e = seg
            # 每个线程使用独立 Session 保证线程安全与连接复用
            sess = requests.Session()
            last_err = None
            for attempt in range(4):
                try:
                    resp = sess.get(self.url, headers={"Range": f"bytes={s}-{e - 1}"}, timeout=60)
                    if resp.status_code not in (200, 206):
                        resp.raise_for_status()
                    return s, resp.content
                except Exception as err:
                    last_err = err
                    time.sleep(0.8 * (2 ** attempt))
            raise RuntimeError(f"下载分片 {s}-{e - 1} 失败: {last_err}")

        done_bytes = 0
        with ThreadPoolExecutor(max_workers=max_workers) as pool:
            futs = [pool.submit(worker, t) for t in tasks]
            for fut in as_completed(futs):
                s, data = fut.result()
                self._insert_cached(s, data)
                self.http_reqs += 1
                self.http_bytes += len(data)
                done_bytes += len(data)
                if done_bytes == total_bytes or self.http_reqs % 8 == 0:
                    print(f"      进度: {done_bytes / 1e6:.2f} / {total_bytes / 1e6:.2f} MB")

    def read(self, n: int | None = -1) -> bytes:
        if self.pos >= self.size:
            return b""
        if n is None or n < 0:
            end = self.size
        else:
            end = min(self.size, self.pos + n)
        if end <= self.pos:
            return b""

        cached = self._lookup_cached(self.pos, end)
        if cached is not None:
            self.pos = end
            return cached

        # 拼接跨越多个相邻缓存分片的数据，若仍有缺口再发一次 Range 请求
        out = bytearray()
        cur = self.pos
        while cur < end:
            idx = bisect.bisect_right(self._starts, cur) - 1
            if idx >= 0 and self._starts[idx] <= cur < self._ends[idx]:
                take_end = min(end, self._ends[idx])
                off = cur - self._starts[idx]
                out.extend(self._chunks[idx][off : off + (take_end - cur)])
                cur = take_end
            else:
                next_cached = self._starts[idx + 1] if (idx + 1) < len(self._starts) else end
                miss_end = min(end, next_cached)
                data = self._fetch_range(cur, miss_end - 1)
                self._insert_cached(cur, data)
                out.extend(data[: miss_end - cur])
                cur = miss_end

        self.pos = end
        return bytes(out)

    def readinto(self, b) -> int:
        data = self.read(len(b))
        n = len(data)
        b[:n] = data
        return n


def _http_get_with_retry(url: str, timeout: int = 30, retries: int = 3) -> requests.Response:
    last_err = None
    for attempt in range(retries):
        try:
            resp = requests.get(url, timeout=timeout)
            resp.raise_for_status()
            return resp
        except Exception as e:
            last_err = e
            time.sleep(1.0 * (2 ** attempt))
    raise RuntimeError(f"GET {url} 失败: {last_err}")


class OvertureParquetCache:
    """在批量拉取多个数据集时复用 STAC 索引、Parquet Footer 与已下载的列块缓存。"""

    def __init__(self, release: str = DEFAULT_RELEASE):
        self.release = release
        self._stac_table = None
        self._parquet_handles: dict[str, tuple[CachedHttpRangeFile, pq.ParquetFile]] = {}

    def get_stac_table(self):
        if self._stac_table is None:
            stac_url = STAC_URL_TEMPLATE.format(release=self.release)
            print(f"[*] 查询 Overture STAC 索引: {stac_url}")
            stac_resp = _http_get_with_retry(stac_url, timeout=30)
            self._stac_table = pq.read_table(io.BytesIO(stac_resp.content))
        return self._stac_table

    def get_parquet(self, url: str) -> tuple[CachedHttpRangeFile, pq.ParquetFile]:
        if url in self._parquet_handles:
            print(f"[*] 复用已连接 Overture 分片缓存: {os.path.basename(url)}")
            return self._parquet_handles[url]

        print(f"[*] 连接 Overture 数据分片: {url}")
        head = requests.head(url, timeout=20)
        head.raise_for_status()
        total_size = int(head.headers["Content-Length"])
        print(f"    文件大小: {total_size / 1e6:.2f} MB，正在读取 Parquet Footer...")

        hf = CachedHttpRangeFile(url, total_size)
        # 预取 Parquet Footer，避免 PyArrow 按小块顺序读取 Footer 触发多次串行 HTTP 请求
        tail = hf._fetch_range(total_size - 8, total_size - 1)
        hf._insert_cached(total_size - 8, tail)
        footer_len = struct.unpack("<I", tail[:4])[0]
        footer_start = max(0, total_size - 8 - footer_len)
        hf.prefetch_spans([(footer_start, total_size - 8)], gap_merge=65536, split_size=262144, max_workers=4)

        pf = pq.ParquetFile(hf)
        self._parquet_handles[url] = (hf, pf)
        return hf, pf


def fetch_overture_buildings_bbox(
    bbox: tuple[float, float, float, float],
    release: str = DEFAULT_RELEASE,
    mirror: str = "aws",
    cache: OvertureParquetCache | None = None,
) -> list[dict]:
    """
    通过 Overture STAC Parquet 索引定位分片文件，并并发 Range 预取匹配的 RowGroup 所需列，
    最终按 bbox 精确过滤并输出去重后的 GeoJSON feature 列表。
    """
    xmin, ymin, xmax, ymax = bbox
    t0 = time.time()
    if cache is None:
        cache = OvertureParquetCache(release=release)
    stac_tbl = cache.get_stac_table()

    stac_filter = (
        (pc.field("collection") == "building")
        & (pc.field("type") == "Feature")
        & (pc.field("bbox", "xmin") < xmax)
        & (pc.field("bbox", "xmax") > xmin)
        & (pc.field("bbox", "ymin") < ymax)
        & (pc.field("bbox", "ymax") > ymin)
    )
    matched = stac_tbl.filter(stac_filter)
    assets_list = matched.column("assets").to_pylist()
    if not assets_list:
        print("[!] STAC 索引中没有与该 bbox 重叠的建筑分片。")
        return []

    mirror_order = ["aws", "azure"] if mirror == "aws" else ["azure", "aws"]
    wanted_roots = {"id", "geometry", "height", "num_floors", "class", "subtype", "bbox"}
    features: list[dict] = []
    seen_ids: set[str] = set()

    for asset in assets_list:
        urls_to_try = [asset[m]["href"] for m in mirror_order if m in asset and "href" in asset[m]]
        if not urls_to_try:
            continue

        last_err = None
        for url in urls_to_try:
            try:
                hf, pf = cache.get_parquet(url)
                bytes_before = hf.http_bytes
                num_rgs = pf.num_row_groups

                # 找到 bbox 统计列下标
                rg0 = pf.metadata.row_group(0)
                bbox_col_idx = {}
                for i in range(pf.metadata.num_columns):
                    path_str = rg0.column(i).path_in_schema
                    if path_str in ("bbox.xmin", "bbox.xmax", "bbox.ymin", "bbox.ymax"):
                        bbox_col_idx[path_str] = i

                matching_rgs = []
                for rg_i in range(num_rgs):
                    m = pf.metadata.row_group(rg_i)
                    s_xmin = m.column(bbox_col_idx["bbox.xmin"]).statistics
                    s_xmax = m.column(bbox_col_idx["bbox.xmax"]).statistics
                    s_ymin = m.column(bbox_col_idx["bbox.ymin"]).statistics
                    s_ymax = m.column(bbox_col_idx["bbox.ymax"]).statistics
                    if (
                        s_xmin.min <= xmax
                        and s_xmax.max >= xmin
                        and s_ymin.min <= ymax
                        and s_ymax.max >= ymin
                    ):
                        matching_rgs.append(rg_i)

                print(f"    RowGroup 总数: {num_rgs}，命中 bbox 的 RowGroup: {matching_rgs}")
                if not matching_rgs:
                    break

                # 只预取所需叶子列块（已在缓存中的分片会自动跳过）
                spans = []
                for rg_i in matching_rgs:
                    m = pf.metadata.row_group(rg_i)
                    for col_i in range(m.num_columns):
                        col_meta = m.column(col_i)
                        root_name = col_meta.path_in_schema.split(".")[0]
                        if root_name not in wanted_roots:
                            continue
                        offsets = [
                            off
                            for off in (
                                col_meta.dictionary_page_offset,
                                col_meta.data_page_offset,
                            )
                            if off is not None and off > 0
                        ]
                        if not offsets:
                            continue
                        start = min(offsets)
                        end = start + col_meta.total_compressed_size
                        spans.append((start, end))

                hf.prefetch_spans(spans, gap_merge=65536, split_size=524288, max_workers=8)

                cols = [c for c in ["id", "geometry", "height", "num_floors", "class", "subtype", "bbox"] if c in pf.schema_arrow.names]
                tbl = pf.read_row_groups(matching_rgs, columns=cols)
                row_filter = (
                    (pc.field("bbox", "xmin") < xmax)
                    & (pc.field("bbox", "xmax") > xmin)
                    & (pc.field("bbox", "ymin") < ymax)
                    & (pc.field("bbox", "ymax") > ymin)
                )
                tbl = tbl.filter(row_filter)
                dl_mb = (hf.http_bytes - bytes_before) / 1e6
                print(f"    分片过滤完成: {tbl.num_rows} 栋建筑（耗时 {time.time() - t0:.2f}s，本次新下载 {dl_mb:.2f} MB）")

                ids = tbl["id"].to_pylist()
                geoms = shapely.from_wkb(tbl["geometry"].to_pylist())
                heights = tbl["height"].to_pylist() if "height" in tbl.column_names else [None] * tbl.num_rows
                floors = tbl["num_floors"].to_pylist() if "num_floors" in tbl.column_names else [None] * tbl.num_rows
                classes = tbl["class"].to_pylist() if "class" in tbl.column_names else [None] * tbl.num_rows
                subtypes = tbl["subtype"].to_pylist() if "subtype" in tbl.column_names else [None] * tbl.num_rows

                for bid, geom, h, fl, cls, sub in zip(ids, geoms, heights, floors, classes, subtypes):
                    if geom is None or geom.is_empty:
                        continue
                    if bid is not None:
                        if bid in seen_ids:
                            continue
                        seen_ids.add(bid)
                    features.append({
                        "type": "Feature",
                        "id": bid,
                        "geometry": mapping(geom),
                        "properties": {
                            "id": bid,
                            "height": float(h) if h is not None else None,
                            "num_floors": int(fl) if fl is not None else None,
                            "class": cls,
                            "subtype": sub,
                        },
                    })
                last_err = None
                break
            except Exception as err:
                last_err = err
                print(f"[!] 镜像 {url} 失败 ({err})，尝试备选镜像...")
        if last_err is not None:
            raise last_err

    return features


# ---------------------------------------------------------------------------
# 3. 点云地面高程基准与建筑高度融合
# ---------------------------------------------------------------------------

class PointCloudGroundHelper:
    """从第一帧局部点云中构建 2D 地面高程栅格与点云空间索引。"""

    def __init__(self, ply_path: str, cell_size: float = 50.0):
        if not os.path.exists(ply_path):
            raise FileNotFoundError(f"未找到点云文件: {ply_path}")
        pcd = o3d.io.read_point_cloud(ply_path)
        self.points = np.asarray(pcd.points, dtype=np.float64)
        if len(self.points) == 0:
            raise ValueError(f"点云为空: {ply_path}")

        self.cell_size = cell_size
        gx = np.floor(self.points[:, 0] / cell_size).astype(np.int64)
        gy = np.floor(self.points[:, 1] / cell_size).astype(np.int64)

        # 按网格聚合，取第 10 百分位高度作为地面估计（鲁棒抑制地上建筑和零星噪声）
        order = np.lexsort((gy, gx))
        gx_s = gx[order]
        gy_s = gy[order]
        z_s = self.points[order, 2]

        diff = np.empty(len(gx_s), dtype=bool)
        diff[0] = True
        diff[1:] = (gx_s[1:] != gx_s[:-1]) | (gy_s[1:] != gy_s[:-1])
        split_idx = np.flatnonzero(diff)

        centers = []
        ground_zs = []
        for i in range(len(split_idx)):
            s = split_idx[i]
            e = split_idx[i + 1] if i + 1 < len(split_idx) else len(gx_s)
            if e - s >= 5:
                centers.append(((gx_s[s] + 0.5) * cell_size, (gy_s[s] + 0.5) * cell_size))
                ground_zs.append(float(np.percentile(z_s[s:e], 10.0)))

        self.cell_centers = np.array(centers, dtype=np.float64)
        self.cell_z = np.array(ground_zs, dtype=np.float64)
        self.global_ground_z = float(np.median(self.cell_z))
        self.ground_tree = cKDTree(self.cell_centers)
        self.xy_tree = cKDTree(self.points[:, :2])

    def query_ground_z(self, x: float, y: float) -> float:
        dists, idxs = self.ground_tree.query([x, y], k=min(4, len(self.cell_z)))
        if np.ndim(dists) == 0:
            return float(self.cell_z[int(idxs)])
        if dists[0] < 1e-6:
            return float(self.cell_z[int(idxs[0])])
        if dists[0] > 500.0:
            return self.global_ground_z
        w = 1.0 / np.maximum(dists, 1.0)
        return float(np.sum(w * self.cell_z[idxs]) / np.sum(w))

    def estimate_building_height(self, poly_local: Polygon, z_base: float, buf_m: float = 3.0) -> float | None:
        """若建筑物局部轮廓内存在足够高的非地面点，则用局部点云 P95 - z_base 估算楼高。"""
        cx, cy = poly_local.centroid.x, poly_local.centroid.y
        minx, miny, maxx, maxy = poly_local.bounds
        radius = 0.5 * math.hypot(maxx - minx, maxy - miny) + buf_m
        cand_idx = self.xy_tree.query_ball_point([cx, cy], r=radius)
        if len(cand_idx) < 3:
            return None

        cand_pts = self.points[cand_idx]
        buffered = poly_local.buffer(buf_m)
        mask = shapely.contains_xy(buffered, cand_pts[:, 0], cand_pts[:, 1])
        inside = cand_pts[mask]
        if len(inside) < 3:
            return None

        dz = float(np.percentile(inside[:, 2], 95.0) - z_base)
        if dz < 3.0:
            return None
        return float(np.clip(dz, 3.0, 150.0))


# ---------------------------------------------------------------------------
# 4. 3D 白模网格拉伸与 OBB 包围盒提取
# ---------------------------------------------------------------------------

def _clean_polygon(geom) -> list[Polygon]:
    """将 Polygon / MultiPolygon / GeometryCollection 规范化为合法非退化 Polygon 列表。"""
    if geom is None or geom.is_empty:
        return []
    if not geom.is_valid:
        geom = shapely.make_valid(geom)
    if geom.is_empty:
        return []

    polys: list[Polygon] = []
    gtype = geom.geom_type
    if gtype == "Polygon":
        if geom.area >= 1.0:
            polys.append(orient(geom, sign=1.0))
    elif gtype in ("MultiPolygon", "GeometryCollection"):
        for sub in geom.geoms:
            polys.extend(_clean_polygon(sub))
    return polys


def compute_obb_params(poly_local: Polygon, projector: RadarCoordinateProjector) -> dict:
    """计算局部平面内最小外接旋转矩形，并反算中心 GPS 与长宽高。"""
    mrr = poly_local.minimum_rotated_rectangle
    coords = list(mrr.exterior.coords)
    if len(coords) < 4:
        minx, miny, maxx, maxy = poly_local.bounds
        cx, cy = 0.5 * (minx + maxx), 0.5 * (miny + maxy)
        dx, dy = maxx - minx, maxy - miny
        length, width = max(dx, dy), min(dx, dy)
        yaw_local_deg = 0.0 if dx >= dy else 90.0
    else:
        p0, p1, p2 = np.array(coords[0]), np.array(coords[1]), np.array(coords[2])
        e1 = p1 - p0
        e2 = p2 - p1
        l1 = float(np.linalg.norm(e1))
        l2 = float(np.linalg.norm(e2))
        if l1 >= l2:
            length, width = l1, l2
            main_vec = e1
        else:
            length, width = l2, l1
            main_vec = e2
        cx = float(mrr.centroid.x)
        cy = float(mrr.centroid.y)
        yaw_local_deg = math.degrees(math.atan2(main_vec[1], main_vec[0]))

    lon_c, lat_c = projector.local_xy_to_wgs84(cx, cy)
    # 局部雷达角 (X=0, 逆时针) 转正北顺时针方位角
    e_vec = projector.cos_c * math.cos(math.radians(yaw_local_deg)) + projector.sin_c * math.sin(math.radians(yaw_local_deg))
    n_vec = -projector.sin_c * math.cos(math.radians(yaw_local_deg)) + projector.cos_c * math.sin(math.radians(yaw_local_deg))
    yaw_north_deg = math.degrees(math.atan2(e_vec, n_vec)) % 180.0

    return {
        "obb_poly": mrr,
        "center_local_xy": [round(cx, 3), round(cy, 3)],
        "center_wgs84_lonlat": [round(float(lon_c), 7), round(float(lat_c), 7)],
        "length_m": round(float(length), 3),
        "width_m": round(float(width), 3),
        "yaw_local_deg": round(float(yaw_local_deg), 2),
        "yaw_north_deg": round(float(yaw_north_deg), 2),
    }


def _color_for_building(color_mode: str, height: float, height_source: str):
    if color_mode == "source":
        if height_source == "overture_height":
            return (0.20, 0.78, 0.45), (0.16, 0.65, 0.38), (0.14, 0.55, 0.32)
        if height_source == "overture_floors":
            return (0.25, 0.70, 0.92), (0.20, 0.58, 0.80), (0.16, 0.48, 0.68)
        if height_source == "pointcloud_est":
            return (0.96, 0.68, 0.22), (0.84, 0.58, 0.18), (0.72, 0.50, 0.15)
        return (0.82, 0.84, 0.88), (0.72, 0.74, 0.78), (0.64, 0.66, 0.70)
    if color_mode == "height":
        t = min(1.0, max(0.0, (height - 6.0) / 80.0))
        # 低层淡蓝灰 -> 高层暖白橙
        r = 0.70 + 0.28 * t
        g = 0.78 + 0.12 * (1.0 - abs(2.0 * t - 1.0)) - 0.25 * max(0.0, t - 0.5)
        b = 0.92 - 0.55 * t
        return (r, g, b), (r * 0.88, g * 0.88, b * 0.88), (r * 0.78, g * 0.78, b * 0.78)
    # white (默认纯净建筑白模)
    return (0.96, 0.96, 0.97), (0.83, 0.85, 0.88), (0.72, 0.74, 0.78)


def extrude_polygon_to_mesh_buffers(
    poly: Polygon,
    z_base: float,
    height: float,
    roof_color: tuple[float, float, float],
    wall_color: tuple[float, float, float],
    floor_color: tuple[float, float, float],
    all_verts: list,
    all_tris: list,
    all_norms: list,
    all_cols: list,
):
    """
    将带内孔（可选）的 2D 多边形拉伸为带硬边法线与顶点色的 3D 闭合白模。
    每个墙面、顶面、底面使用独立顶点，保证 90° 建筑棱角在渲染器中锐利不发糊。
    """
    poly = orient(poly, sign=1.0)
    z_top = z_base + height

    # 1. 顶面与底面三角剖分
    try:
        tri_coll = shapely.constrained_delaunay_triangles(poly)
        tri_geoms = tri_coll.geoms if hasattr(tri_coll, "geoms") else [tri_coll]
    except Exception:
        tri_geoms = []

    if not tri_geoms:
        # 极端退化几何兜底为最小旋转矩形
        mrr = orient(poly.minimum_rotated_rectangle, sign=1.0)
        tri_geoms = shapely.constrained_delaunay_triangles(mrr).geoms

    for tg in tri_geoms:
        coords = list(tg.exterior.coords)
        if len(coords) < 4:
            continue
        p0, p1, p2 = coords[0][:2], coords[1][:2], coords[2][:2]
        cross = (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0])
        if abs(cross) < 1e-8:
            continue
        if cross < 0:
            p1, p2 = p2, p1

        # 顶面 (+Z)
        base_idx = len(all_verts)
        all_verts.extend([(p0[0], p0[1], z_top), (p1[0], p1[1], z_top), (p2[0], p2[1], z_top)])
        all_norms.extend([(0.0, 0.0, 1.0)] * 3)
        all_cols.extend([roof_color] * 3)
        all_tris.append((base_idx, base_idx + 1, base_idx + 2))

        # 底面 (-Z)
        base_idx = len(all_verts)
        all_verts.extend([(p0[0], p0[1], z_base), (p2[0], p2[1], z_base), (p1[0], p1[1], z_base)])
        all_norms.extend([(0.0, 0.0, -1.0)] * 3)
        all_cols.extend([floor_color] * 3)
        all_tris.append((base_idx, base_idx + 1, base_idx + 2))

    # 2. 外边界与内天井墙面（外环 CCW -> 右手法则外法向为 (dy, -dx, 0)；内环 CW 同理）
    rings = [list(poly.exterior.coords)] + [list(ring.coords) for ring in poly.interiors]
    for ring in rings:
        for i in range(len(ring) - 1):
            x0, y0 = ring[i][0], ring[i][1]
            x1, y1 = ring[i + 1][0], ring[i + 1][1]
            dx, dy = x1 - x0, y1 - y0
            elen = math.hypot(dx, dy)
            if elen < 1e-4:
                continue
            nx, ny = dy / elen, -dx / elen

            base_idx = len(all_verts)
            all_verts.extend([
                (x0, y0, z_base),
                (x1, y1, z_base),
                (x1, y1, z_top),
                (x0, y0, z_top),
            ])
            all_norms.extend([(nx, ny, 0.0)] * 4)
            all_cols.extend([wall_color] * 4)
            all_tris.append((base_idx, base_idx + 1, base_idx + 2))
            all_tris.append((base_idx, base_idx + 2, base_idx + 3))


def save_mesh_ply(out_path: str, verts: list, tris: list, norms: list, cols: list):
    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(np.asarray(verts, dtype=np.float64))
    mesh.triangles = o3d.utility.Vector3iVector(np.asarray(tris, dtype=np.int32))
    mesh.vertex_normals = o3d.utility.Vector3dVector(np.asarray(norms, dtype=np.float64))
    mesh.vertex_colors = o3d.utility.Vector3dVector(np.asarray(cols, dtype=np.float64))
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    ok = o3d.io.write_triangle_mesh(out_path, mesh, write_ascii=False)
    if not ok:
        raise RuntimeError(f"写出 PLY 网格失败: {out_path}")


# ---------------------------------------------------------------------------
# 5. 多帧数据集联合覆盖范围计算与主流程
# ---------------------------------------------------------------------------

def compute_dataset_union_coverage(
    frames: list[dict],
    range_m: float = 4000.0,
    width_m: float = 6000.0,
    include_ply_hull: bool = True,
    buffer_m: float = 50.0,
) -> tuple[shapely.Geometry, tuple[float, float, float, float], float]:
    """
    将数据集内所有帧的覆盖多边形投影至 WGS-84 并求并集。
    若 include_ply_hull=True 且对应帧点云存在，则每帧覆盖为 (名义扇形 ∪ 实际点云2D凸包)，
    保证全量实测点云与名义扫描扇区 100% 落入并集范围内。
    """
    fan_local = build_fan_sector_local(range_m, width_m, num_arc_pts=64)
    per_frame_wgs84 = []

    for frame in frames:
        projector = RadarCoordinateProjector(frame["lat"], frame["lon"], frame["course"])
        local_cov = fan_local

        if include_ply_hull and os.path.exists(frame["ply_path"]):
            pcd = o3d.io.read_point_cloud(frame["ply_path"])
            pts = np.asarray(pcd.points, dtype=np.float64)
            if len(pts) >= 3:
                hull = ConvexHull(pts[:, :2])
                ply_hull = Polygon(pts[hull.vertices, :2])
                if not ply_hull.is_valid:
                    ply_hull = shapely.make_valid(ply_hull)
                local_cov = local_cov.union(ply_hull)

        if buffer_m > 0.0:
            local_cov = local_cov.buffer(buffer_m)

        wgs84_cov = shapely_transform(lambda x, y, z=None: projector.local_xy_to_wgs84(x, y), local_cov)
        per_frame_wgs84.append(wgs84_cov)

    union_wgs84 = unary_union(per_frame_wgs84)
    lon_min, lat_min, lon_max, lat_max = union_wgs84.bounds
    pad_deg = 0.0002
    query_bbox = (lon_min - pad_deg, lat_min - pad_deg, lon_max + pad_deg, lat_max + pad_deg)

    mid_lon = 0.5 * (lon_min + lon_max)
    mid_lat = 0.5 * (lat_min + lat_max)
    center_proj = RadarCoordinateProjector(mid_lat, mid_lon, 0.0)
    union_local_m = shapely_transform(lambda x, y, z=None: center_proj.wgs84_to_local_xy(x, y, z), union_wgs84)
    area_km2 = float(union_local_m.area / 1e6)

    return union_wgs84, query_bbox, area_km2


def run_dataset_geojson_pipeline(args):
    """按数据集每一帧叠加后的联合覆盖面积，批量拉取 Overture 建筑信息并存至对应数据集目录。"""
    target_dirs = args.dataset_dirs if args.dataset_dirs else DEFAULT_CITY_DATASETS
    cache = OvertureParquetCache(release=args.release)
    batch_summary = []

    print("=" * 72)
    print(f"[*] 启动数据集级 Overture 建筑先验批量拉取模式 (共 {len(target_dirs)} 个数据集)")
    print(f"    输出文件名: {args.geojson_name} | 融合点云实际凸包: {args.include_ply_hull} | 外扩余量: {args.coverage_buffer_m:.1f} m")

    for dataset_dir in target_dirs:
        print("\n" + "-" * 72)
        print(f"[*] 处理数据集: {dataset_dir}")
        out_geojson = os.path.join(dataset_dir, args.geojson_name)

        if os.path.exists(out_geojson) and not args.force_download:
            with open(out_geojson, "r", encoding="utf-8") as f:
                existing = json.load(f)
            meta = existing.get("metadata", {})
            n_feats = len(existing.get("features", []))
            print(f"    已存在缓存文件，跳过下载（使用 --force-download 可重新拉取）: {out_geojson}")
            print(f"    建筑数: {n_feats}, 覆盖面积: {meta.get('coverage_area_km2', '?')} km²")
            batch_summary.append({
                "dataset_dir": dataset_dir,
                "geojson_path": out_geojson,
                "frame_count": meta.get("frame_count", "?"),
                "area_km2": meta.get("coverage_area_km2", "?"),
                "building_count": n_feats,
                "with_height": meta.get("with_height_count", "?"),
                "with_floors": meta.get("with_floors_count", "?"),
            })
            continue

        frames = load_all_frames(dataset_dir)
        union_wgs84, query_bbox, area_km2 = compute_dataset_union_coverage(
            frames,
            range_m=args.range_m,
            width_m=args.width_m,
            include_ply_hull=args.include_ply_hull,
            buffer_m=args.coverage_buffer_m,
        )
        print(f"    帧数: {len(frames)} | 联合覆盖面积: {area_km2:.2f} km²")
        print(f"    联合覆盖 WGS-84 BBox: lon=[{query_bbox[0]:.6f}, {query_bbox[2]:.6f}], lat=[{query_bbox[1]:.6f}, {query_bbox[3]:.6f}]")

        bbox_features = fetch_overture_buildings_bbox(
            query_bbox,
            release=args.release,
            mirror=args.mirror,
            cache=cache,
        )

        union_prep = prep(union_wgs84)
        clipped_features = []
        seen_ids = set()
        with_height = 0
        with_floors = 0

        for feat in bbox_features:
            geom = shape(feat["geometry"])
            if not union_prep.intersects(geom):
                continue
            bid = feat.get("id")
            if bid is not None:
                if bid in seen_ids:
                    continue
                seen_ids.add(bid)
            props = feat.get("properties", {})
            if props.get("height") is not None:
                with_height += 1
            if props.get("num_floors") is not None:
                with_floors += 1
            clipped_features.append(feat)

        fc = {
            "type": "FeatureCollection",
            "metadata": {
                "dataset_dir": dataset_dir,
                "release": args.release,
                "frame_count": len(frames),
                "frame_keys": [f["frame_key"] for f in frames],
                "fan_range_m": args.range_m,
                "fan_width_m": args.width_m,
                "include_ply_hull": args.include_ply_hull,
                "coverage_buffer_m": args.coverage_buffer_m,
                "coverage_bbox_wgs84": [round(float(v), 7) for v in query_bbox],
                "coverage_area_km2": round(area_km2, 3),
                "bbox_feature_count": len(bbox_features),
                "clipped_building_count": len(clipped_features),
                "with_height_count": with_height,
                "with_floors_count": with_floors,
            },
            "features": clipped_features,
        }
        with open(out_geojson, "w", encoding="utf-8") as f:
            json.dump(fc, f, ensure_ascii=False)

        size_mb = os.path.getsize(out_geojson) / 1e6
        print(
            f"[✓] 已保存 {out_geojson} ({size_mb:.2f} MB) | "
            f"BBox={len(bbox_features)} -> 并集裁剪={len(clipped_features)} 栋 "
            f"(含height={with_height}, 含num_floors={with_floors})"
        )
        batch_summary.append({
            "dataset_dir": dataset_dir,
            "geojson_path": out_geojson,
            "frame_count": len(frames),
            "area_km2": round(area_km2, 2),
            "building_count": len(clipped_features),
            "with_height": with_height,
            "with_floors": with_floors,
        })

    print("\n" + "=" * 72)
    print("[✓] 全部数据集处理完成汇总：")
    for row in batch_summary:
        print(
            f"  - {row['dataset_dir']:24s} | 帧数={str(row['frame_count']):>2s} | "
            f"覆盖={str(row['area_km2']):>6s} km² | 建筑={row['building_count']} 栋 "
            f"(height={row['with_height']}, floors={row['with_floors']}) -> {row['geojson_path']}"
        )
    print("=" * 72)


def run_pipeline(args):
    os.makedirs(args.output_dir, exist_ok=True)
    frame_tag = f"frame{args.frame_index + 1}"

    # 1. 读取该帧 GPS 与航向角
    frame = load_frame_info(args.dataset_dir, args.frame_index)
    print("=" * 72)
    print(f"[*] 目标帧 ({frame_tag}): {frame['frame_key']}")
    print(f"    点云文件: {frame['ply_path']}")
    print(f"    载机 GPS: Lat={frame['lat']:.7f}, Lon={frame['lon']:.7f}, Alt={frame['alt']:.2f} m, Course={frame['course']:.4f}°")

    projector = RadarCoordinateProjector(frame["lat"], frame["lon"], frame["course"])
    fan_local = build_fan_sector_local(args.range_m, args.width_m, num_arc_pts=64)
    fan_wgs84 = shapely_transform(lambda x, y, z=None: projector.local_xy_to_wgs84(x, y), fan_local)

    lon_min, lat_min, lon_max, lat_max = fan_wgs84.bounds
    pad_deg = 0.0005  # 约 50m 查询余量，下载后再精确按局部扇形裁剪
    query_bbox = (lon_min - pad_deg, lat_min - pad_deg, lon_max + pad_deg, lat_max + pad_deg)
    print(f"    扇形覆盖 (局部米制): 径向 0~{args.range_m:.0f}m, 弦宽 {args.width_m:.0f}m, 半张角 {math.degrees(math.asin(min(1.0, (args.width_m*0.5)/args.range_m))):.2f}°")
    print(f"    推算 WGS-84 BBox: lon=[{query_bbox[0]:.6f}, {query_bbox[2]:.6f}], lat=[{query_bbox[1]:.6f}, {query_bbox[3]:.6f}]")

    # 读取点云辅助（用于地面 Z 对齐、缺失高度估计以及打印点云实际覆盖对照）
    ground_helper = None
    if os.path.exists(frame["ply_path"]) and (args.z_mode == "pointcloud" or args.height_mode == "hybrid"):
        print(f"[*] 加载帧点云用于地面高程对齐与高度融合...")
        ground_helper = PointCloudGroundHelper(frame["ply_path"], cell_size=50.0)
        pc_lon, pc_lat = projector.local_xy_to_wgs84(ground_helper.points[:, 0], ground_helper.points[:, 1])
        print(f"    点云点数: {len(ground_helper.points)}，全局地面参考 Z≈{ground_helper.global_ground_z:.2f} m")
        print(f"    点云实测 WGS-84 范围: lon=[{pc_lon.min():.6f}, {pc_lon.max():.6f}], lat=[{pc_lat.min():.6f}, {pc_lat.max():.6f}]")

    # 2. 获取或加载缓存的 Overture Maps 建筑物数据（优先复用输出目录缓存或数据集级 GeoJSON）
    geojson_path = os.path.join(args.output_dir, f"overture_buildings_{frame_tag}.geojson")
    dataset_geojson_path = os.path.join(args.dataset_dir, args.geojson_name)
    if os.path.exists(geojson_path) and not args.force_download:
        print(f"[*] 读取帧级本地缓存 GeoJSON: {geojson_path}")
        with open(geojson_path, "r", encoding="utf-8") as f:
            fc = json.load(f)
        features = fc.get("features", [])
        print(f"    共加载 {len(features)} 条建筑要素。")
    elif os.path.exists(dataset_geojson_path) and not args.force_download:
        print(f"[*] 复用数据集级离线 GeoJSON: {dataset_geojson_path}")
        with open(dataset_geojson_path, "r", encoding="utf-8") as f:
            fc = json.load(f)
        features = fc.get("features", [])
        print(f"    共加载 {len(features)} 条建筑要素。")
    else:
        features = fetch_overture_buildings_bbox(query_bbox, release=args.release, mirror=args.mirror)
        fc = {
            "type": "FeatureCollection",
            "metadata": {
                "frame_key": frame["frame_key"],
                "release": args.release,
                "query_bbox": list(query_bbox),
            },
            "features": features,
        }
        with open(geojson_path, "w", encoding="utf-8") as f:
            json.dump(fc, f, ensure_ascii=False)
        print(f"[*] 已缓存原始 Overture GeoJSON 至: {geojson_path}")

    if not features:
        raise RuntimeError("未获取到任何 Overture Maps 建筑要素，请检查 bbox 或网络状态。")

    # 3. 投影至局部雷达坐标系、扇形裁剪、计算 z_base / 高度 / OBB
    fan_prep = prep(fan_local)
    verts_fp, tris_fp, norms_fp, cols_fp = [], [], [], []
    verts_obb, tris_obb, norms_obb, cols_obb = [], [], [], []
    building_summaries = []
    source_counter = Counter()

    for feat in features:
        geom_wgs84 = shape(feat["geometry"])
        geom_local = shapely_transform(lambda x, y, z=None: projector.wgs84_to_local_xy(x, y, z), geom_wgs84)
        if not fan_prep.intersects(geom_local):
            continue

        polys = _clean_polygon(geom_local)
        if not polys:
            continue

        props = feat.get("properties", {})
        ov_h = props.get("height")
        ov_fl = props.get("num_floors")

        for part_idx, poly in enumerate(polys):
            if not fan_prep.intersects(poly):
                continue

            cx, cy = float(poly.centroid.x), float(poly.centroid.y)
            z_base = ground_helper.query_ground_z(cx, cy) if (args.z_mode == "pointcloud" and ground_helper is not None) else 0.0

            if ov_h is not None and ov_h > 0:
                height = float(ov_h)
                h_src = "overture_height"
            elif ov_fl is not None and ov_fl > 0:
                height = float(ov_fl) * args.floor_height
                h_src = "overture_floors"
            elif args.height_mode == "hybrid" and ground_helper is not None:
                est_h = ground_helper.estimate_building_height(poly, z_base)
                if est_h is not None:
                    height = est_h
                    h_src = "pointcloud_est"
                else:
                    height = float(args.default_height)
                    h_src = "default"
            else:
                height = float(args.default_height)
                h_src = "default"

            source_counter[h_src] += 1
            roof_c, wall_c, floor_c = _color_for_building(args.color_mode, height, h_src)

            extrude_polygon_to_mesh_buffers(
                poly, z_base, height, roof_c, wall_c, floor_c,
                verts_fp, tris_fp, norms_fp, cols_fp,
            )

            obb_info = compute_obb_params(poly, projector)
            if args.also_save_obb_ply:
                extrude_polygon_to_mesh_buffers(
                    obb_info["obb_poly"], z_base, height, roof_c, wall_c, floor_c,
                    verts_obb, tris_obb, norms_obb, cols_obb,
                )

            building_summaries.append({
                "id": f"{props.get('id')}_{part_idx}" if len(polys) > 1 else props.get("id"),
                "class": props.get("class"),
                "center_wgs84_lonlat": obb_info["center_wgs84_lonlat"],
                "center_local_xy": obb_info["center_local_xy"],
                "z_base_m": round(float(z_base), 3),
                "length_m": obb_info["length_m"],
                "width_m": obb_info["width_m"],
                "height_m": round(float(height), 3),
                "yaw_local_deg": obb_info["yaw_local_deg"],
                "yaw_north_deg": obb_info["yaw_north_deg"],
                "footprint_area_m2": round(float(poly.area), 2),
                "height_source": h_src,
            })

    if not building_summaries:
        raise RuntimeError("扇形范围裁剪后建筑数量为 0，请检查坐标系转换或范围参数。")

    # 4. 写出白模 PLY 与建筑参数摘要 JSON
    ply_out = os.path.join(args.output_dir, f"overture_buildings_{frame_tag}.ply")
    save_mesh_ply(ply_out, verts_fp, tris_fp, norms_fp, cols_fp)

    obb_ply_out = os.path.join(args.output_dir, f"overture_buildings_{frame_tag}_obb.ply")
    if args.also_save_obb_ply:
        save_mesh_ply(obb_ply_out, verts_obb, tris_obb, norms_obb, cols_obb)

    summary_out = os.path.join(args.output_dir, f"overture_buildings_{frame_tag}_summary.json")
    summary_payload = {
        "frame": frame,
        "fan_coverage": {
            "range_m": args.range_m,
            "width_m": args.width_m,
            "query_bbox_wgs84": list(query_bbox),
        },
        "options": {
            "release": args.release,
            "z_mode": args.z_mode,
            "height_mode": args.height_mode,
            "floor_height": args.floor_height,
            "default_height": args.default_height,
            "color_mode": args.color_mode,
        },
        "stats": {
            "bbox_feature_count": len(features),
            "fan_building_count": len(building_summaries),
            "height_sources": dict(source_counter),
            "footprint_mesh_vertices": len(verts_fp),
            "footprint_mesh_triangles": len(tris_fp),
        },
        "buildings": building_summaries,
    }
    with open(summary_out, "w", encoding="utf-8") as f:
        json.dump(summary_payload, f, indent=2, ensure_ascii=False)

    print("-" * 72)
    print(f"[✓] 成功生成 {len(building_summaries)} 栋建筑物白模！")
    print(f"    高度来源统计: {dict(source_counter)}")
    print(f"    精确轮廓白模 PLY: {ply_out} ({len(verts_fp)} 顶点, {len(tris_fp)} 三角面)")
    if args.also_save_obb_ply:
        print(f"    OBB 包围盒白模 PLY: {obb_ply_out} ({len(verts_obb)} 顶点, {len(tris_obb)} 三角面)")
    print(f"    建筑 GPS/长宽高摘要: {summary_out}")
    print("=" * 72)


def main():
    parser = argparse.ArgumentParser(description="从 Overture Maps 获取单帧白模或整套数据集联合覆盖 GeoJSON 建筑先验")
    parser.add_argument("--mode", type=str, choices=["frame", "dataset"], default="frame", help="运行模式：frame=单帧白模PLY，dataset=整套数据集联合覆盖GeoJSON")
    parser.add_argument("--dataset-dir", type=str, default=DEFAULT_DATASET_DIR, help="frame 模式下包含 extend_data.json 和点云的数据集目录")
    parser.add_argument("--dataset-dirs", nargs="+", default=None, help="dataset 模式下待批量处理的数据集目录列表（默认 4 个 City 数据集）")
    parser.add_argument("--geojson-name", type=str, default="overture_buildings.geojson", help="dataset 模式下保存在各数据集目录的 GeoJSON 文件名")
    parser.add_argument("--include-ply-hull", dest="include_ply_hull", action="store_true", default=True, help="dataset 模式下将每帧实测点云凸包并入覆盖范围")
    parser.add_argument("--no-ply-hull", dest="include_ply_hull", action="store_false", help="dataset 模式下仅按名义扇形并集覆盖")
    parser.add_argument("--coverage-buffer-m", type=float, default=50.0, help="dataset 模式下每帧覆盖多边形外扩缓冲半径（米）")
    parser.add_argument("--frame-index", type=int, default=0, help="按时间排序后的帧索引 (0 表示第一帧)")
    parser.add_argument("--range-m", type=float, default=4000.0, help="扇形覆盖径向半径（米）")
    parser.add_argument("--width-m", type=float, default=6000.0, help="扇形弧端横向宽度（米）")
    parser.add_argument("--release", type=str, default=DEFAULT_RELEASE, help="Overture Maps 发布版本号")
    parser.add_argument("--mirror", type=str, choices=["aws", "azure"], default="aws", help="优先使用的云存储镜像")
    parser.add_argument("--z-mode", type=str, choices=["pointcloud", "flat"], default="pointcloud", help="建筑底面高程对齐模式")
    parser.add_argument("--height-mode", type=str, choices=["hybrid", "overture_only"], default="hybrid", help="建筑高度缺失时是否结合点云估计")
    parser.add_argument("--floor-height", type=float, default=3.0, help="由楼层数估算高度时的单层高（米）")
    parser.add_argument("--default-height", type=float, default=12.0, help="无任何高度先验时的兜底默认高度（米）")
    parser.add_argument("--color-mode", type=str, choices=["white", "source", "height"], default="white", help="白模着色模式")
    parser.add_argument("--output-dir", type=str, default=DEFAULT_OUTPUT_DIR, help="frame 模式输出目录")
    parser.add_argument("--also-save-obb-ply", dest="also_save_obb_ply", action="store_true", default=True, help="同时导出外接旋转矩形 OBB 白模 PLY")
    parser.add_argument("--no-obb-ply", dest="also_save_obb_ply", action="store_false", help="不导出 OBB 白模 PLY")
    parser.add_argument("--force-download", action="store_true", help="忽略本地 GeoJSON 缓存并重新从 Overture 下载")
    args = parser.parse_args()
    if args.mode == "dataset":
        run_dataset_geojson_pipeline(args)
    else:
        run_pipeline(args)


if __name__ == "__main__":
    main()
