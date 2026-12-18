"""跨语言协议黄金向量（shared/protocol/golden_vectors.json）与发布流水线（tools/release.py）单测。"""

from __future__ import annotations

import hashlib
import json
import pathlib
import struct
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for _rel in ("tools", "tools/ota"):
    _d = str(ROOT / _rel)
    if _d not in sys.path:
        sys.path.insert(0, _d)

import esc_sdk  # noqa: E402
import release  # noqa: E402
from upgrade_client import crc8, crc16, encode_frames  # noqa: E402


class TestGoldenVectorsAndRelease(unittest.TestCase):
    """验证共享 CAN-FD 协议黄金向量与发布清单/增量审计逻辑。"""

    def test_golden_can_ids_and_frames(self) -> None:
        """shared/protocol/golden_vectors.json 的 CAN-ID、帧字节流与 CRC 须逐字节匹配。"""
        gv_path = ROOT / "shared/protocol/golden_vectors.json"
        gv = json.loads(gv_path.read_text(encoding="utf-8"))

        for cid in gv["can_ids"]:
            encoded = (
                (int(cid["priority"]) << 26)
                | (0xEF << 16)
                | (int(cid["destination_node"]) << 8)
                | int(cid["source_node"])
            )
            self.assertEqual(encoded, int(cid["can_id_hex"], 16), cid["name"])

        for req in gv["request_frames"]:
            payload = bytes.fromhex(req["payload_hex"])
            frames = encode_frames(
                int(req["node"]), int(req["message_type"]), payload, int(req["sequence"])
            )
            self.assertEqual(len(frames), 1, req["name"])
            can_id, wire = frames[0]
            self.assertEqual(can_id, int(req["can_id_hex"], 16), req["name"])
            self.assertEqual(len(wire), int(req["dlc"]), req["name"])
            self.assertEqual(wire.hex(), req["wire_hex"], req["name"])

        for push in gv["push_frames"]:
            wire = bytes.fromhex(push["wire_hex"])
            self.assertEqual(len(wire), int(push["dlc"]), push["name"])
            magic, ver, flags, src, dst, mtype, seq, plen, rsv = struct.unpack_from(
                "<HBBBBHHIB", wire, 0
            )
            self.assertEqual(magic, 0xA55A)
            self.assertEqual(ver, 1)
            self.assertEqual(flags, int(push["flags"]))
            self.assertEqual(src, int(push["source_node"]))
            self.assertEqual(dst, int(push["destination_node"]))
            self.assertEqual(mtype, int(push["message_type"]))
            self.assertEqual(seq, int(push["sequence"]))
            self.assertEqual(plen, int(push["payload_length"]))
            self.assertEqual(rsv, 0)
            self.assertEqual(crc8(wire[:15]), wire[15])
            end = 16 + plen
            self.assertEqual(crc16(wire[:end]), struct.unpack_from("<H", wire, end)[0])
            session, tick, pos_err_urad, vel_mrads, iq_ma = struct.unpack_from("<IIihh", wire, 16)
            exp = push["expected_fields"]
            self.assertEqual(session, exp["session"])
            self.assertEqual(tick, exp["tick"])
            self.assertEqual(pos_err_urad, exp["pos_err_urad"])
            self.assertEqual(vel_mrads, exp["vel_mrad_s"])
            self.assertEqual(iq_ma, exp["iq_ma"])

    def test_golden_feedback_44b_and_45b_decode(self) -> None:
        """esc_sdk 对 5D 44B 与现役 45B 黄金反馈载荷的解码须与预期字典完全一致。"""
        gv = json.loads((ROOT / "shared/protocol/golden_vectors.json").read_text(encoding="utf-8"))
        fb44 = gv["feedback_payloads"]["v5_44b"]
        snap = esc_sdk.decode_feedback_44b(bytes.fromhex(fb44["payload_hex"]))
        for k, exp_v in fb44["expected"].items():
            self.assertEqual(getattr(snap, k), exp_v, f"v5_44b.{k}")

        fb45 = gv["feedback_payloads"]["legacy_45b"]
        dec45 = esc_sdk.decode_feedback_45b(bytes.fromhex(fb45["payload_hex"]))
        for k, exp_v in fb45["expected"].items():
            self.assertEqual(dec45[k], exp_v, f"legacy_45b.{k}")

    def test_release_manifest_and_delta_computation(self) -> None:
        """release.build_release_manifest 须校验文件哈希并精确计算相对基线的字节增量。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = pathlib.Path(tmp)
            bin_path = tmp_root / "outputs/v5_g431/build/app.bin"
            img_path = tmp_root / "outputs/v5_g431/ota_pkg/image.bin"
            man_path = tmp_root / "outputs/v5_g431/ota_pkg/manifest.bin"
            bin_path.parent.mkdir(parents=True, exist_ok=True)
            img_path.parent.mkdir(parents=True, exist_ok=True)
            bin_bytes = b"\xaa" * 47840
            bin_path.write_bytes(bin_bytes)
            img_path.write_bytes(bin_bytes)
            man_path.write_bytes(b"\x55" * 96)
            sha = hashlib.sha256(bin_bytes).hexdigest()

            summary = {
                "status": "PASS",
                "gates_passed": 9,
                "stm32g431": {
                    "targets": {
                        "loader_app": {
                            "bin": "outputs/v5_g431/build/app.bin",
                            "bin_bytes": 47840,
                            "bin_sha256": sha,
                            "er_ccm_bytes": 6800,
                            "total_sram_used_bytes": 13888,
                            "max_stack_bytes": 1296,
                        }
                    },
                    "ota_package_verify": {
                        "target": "vector_mini_st_g431",
                        "version": "0x00020002",
                        "image_crc32": "0xE52FAC4F",
                        "default_can_bps": [500000, 2000000],
                        "package_dir": "outputs/v5_g431/ota_pkg",
                    },
                },
            }
            baseline = {
                "stm32g431": {
                    "targets": {
                        "loader_app": {
                            "bin_bytes": 47800,
                            "er_ccm_bytes": 6800,
                            "total_sram_used_bytes": 13888,
                            "max_stack_bytes": 1304,
                        }
                    }
                }
            }
            manifest = release.build_release_manifest(
                summary,
                root=tmp_root,
                git_sha="deadbeef",
                git_branch="feat/test",
                git_dirty=False,
                baseline_doc=baseline,
            )
            self.assertEqual(manifest["app_versions"], ["0x00020002"])
            self.assertEqual(manifest["targets"]["stm32g431:loader_app"]["bin_sha256"], sha)
            delta = manifest["deltas_vs_baseline"]["stm32g431:loader_app"]
            self.assertEqual(delta["bin_bytes"], 40)
            self.assertEqual(delta["fast_ram_bytes"], 0)
            self.assertEqual(delta["max_stack_bytes"], -8)

            # 篡改镜像字节必须触发 SHA-256 校验拦截
            bin_path.write_bytes(b"\xbb" * 47840)
            with self.assertRaises(ValueError):
                release.build_release_manifest(
                    summary,
                    root=tmp_root,
                    git_sha="deadbeef",
                    git_branch="feat/test",
                    git_dirty=False,
                )


if __name__ == "__main__":
    unittest.main()
