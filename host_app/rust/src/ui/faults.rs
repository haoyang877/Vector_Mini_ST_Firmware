//! 全工作区共用的故障码、红灯和显式清错；离线/过期不得伪装正常。
use super::*;

fn fault_names(bits: u32, hardware: u16, app_version: u32) -> String {
    if bits == 0 {
        return "无故障".into();
    }
    let unique_faults = match (hardware, app_version) {
        (1, 1..=0x00ff_ffff) => app_version >= 0x00010700,
        (2, 1..=0x00ff_ffff) => app_version >= 0x00010b00,
        _ => return "故障编码版本未知".into(),
    };
    let mut names = vec![];
    let mut known = 0;
    let retirement_version = if hardware == 2 { 0x00010b01 } else { 0x00010701 };
    let mut retired = if app_version >= retirement_version {
        (1 << 4) | (1 << 7) | (1 << 11) | (1 << 14) | (1 << 28)
    } else {
        0
    };
    if crate::device::feedback_v2_2(hardware, app_version) {
        retired |= (1 << 3) | (1 << 12) | (1 << 26);
    }
    if crate::device::feedback_v2_3(hardware, app_version) {
        retired |= 1 << 15;
    }
    if crate::device::feedback_v2_4(hardware, app_version) {
        retired |= (1 << 9) | (1 << 27);
    }
    let mut append_fault = |bit: usize, name: &str, details: u32| {
        let mask = 1u32 << bit;
        if retired & mask != 0 {
            return;
        }
        known |= mask;
        if bits & mask != 0 && bits & details == 0 {
            names.push(name.to_owned());
        }
    };
    if unique_faults {
        for (bit, name) in [
            "过流", // 0
            "过压",
            "欠压",
            "电压模式电流超限",
            "MCU过温",
            "编码器故障", // 5
            "CAN断连",
            "极对数非法",
            "无感控制故障",
            "控制执行异常",
            "参数非法", // 10
            "温度传感器故障",
            "自检超时",
            "编码器未标定",
            "电机绕组热保护",
            "快采样持续停滞", // 15
            "母线过流",
            "电机NTC过温",
            "电流零偏校准故障",
            "相电阻辨识故障",
            "相电感辨识故障", // 20
            "摩擦辨识故障",
            "齿槽补偿标定故障",
            "线性Hall标定故障",
            "标定结果保存故障",
            "标定超速", // 25
            "电气测量持续无效",
            "电机NTC持续无效或过期",
            "外环持续延迟",
        ]
        .into_iter()
        .enumerate()
        {
            append_fault(bit, name, 0);
        }
        append_fault(31, "未知内部故障", 0);
    } else {
        let at32_protections = hardware == 2 && app_version >= 0x00010a00;
        for (bit, name) in [
            (0, "过流"),
            (1, "过压"),
            (2, "欠压"),
            (4, "MCU过温"),
            (5, "编码器"),
            (6, "CAN断连"),
            (9, "参数或标定"),
            (10, "参数非法"),
            (13, "编码器未标定"),
            (12, "传感器或其他故障"),
            (14, "校零/标定"),
            (15, "辨识故障"),
            (
                16,
                if at32_protections {
                    "母线过流"
                } else {
                    "电机绕组热保护"
                },
            ),
            (17, "电机NTC过温"),
            (18, "电流零偏校准故障"),
            (19, "相电阻辨识故障"),
            (20, "相电感辨识故障"),
            (21, "摩擦辨识故障"),
            (22, "齿槽补偿标定故障"),
            (23, "线性Hall标定故障"),
            (24, "标定结果保存故障"),
            (25, "标定超速"),
        ] {
            let details = match bit {
                9 => (1 << 10) | (1 << 13),
                14 => (1 << 18) | (1 << 22) | (1 << 23) | (1 << 24) | (1 << 25),
                15 => (1 << 19) | (1 << 20) | (1 << 21),
                _ => 0,
            };
            append_fault(bit, name, details);
        }
    }
    if bits & !known != 0 {
        names.push(format!("未知位0x{:08X}", bits & !known));
    }
    names.join("、")
}

impl HostApp {
    fn can_clear_fault(&self) -> bool {
        self.motion_ready()
            && self.snapshot.compatible(&self.target, &self.bound_uid)
            && self.snapshot.feedback_fresh()
            && self.snapshot.faults != 0
            && !self
                .snapshot
                .calibration
                .as_ref()
                .is_some_and(crate::calibration::Job::active)
    }
    pub(super) fn fault_status_bar(&mut self, ui: &mut egui::Ui) {
        let c = Palette::from_ctx(ui.ctx());
        let fresh = self.connected && self.snapshot.feedback_fresh();
        let fault = self.snapshot.faults != 0;
        let app_version = if self.snapshot.identity_fresh() && self.snapshot.role == 1 {
            self.snapshot.app_version
        } else {
            0
        };
        let (label, color) = match (fresh, fault) {
            (true, true) => ("设备故障", c.danger),
            (true, false) => ("无故障", Color32::from_rgb(69, 170, 113)),
            (false, true) => ("历史故障 · 当前未知", c.danger),
            _ => ("故障状态未知", c.muted),
        };
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("●").color(color));
            ui.label(RichText::new(label).color(color));
            ui.monospace(if fresh || fault {
                format!("0x{:08X}", self.snapshot.faults)
            } else {
                "—".into()
            })
            .on_hover_text(fault_names(
                self.snapshot.faults,
                self.snapshot.hardware,
                app_version,
            ));
            if fresh && self.snapshot.warnings != 0 {
                let known = crate::device::feedback_warning_mask(self.snapshot.hardware, app_version);
                let mut names: Vec<_> = [
                    "快采样停更",
                    "电气测量无效",
                    "电机NTC无效或过期",
                    "外环延迟",
                ]
                .iter()
                .enumerate()
                .filter_map(|(bit, name)| {
                    (self.snapshot.warnings & known & (1 << bit) != 0).then(|| (*name).to_owned())
                })
                .collect();
                let unknown = self.snapshot.warnings & !known;
                if unknown != 0 {
                    names.push(format!("未知告警位0x{unknown:X}"));
                }
                ui.label(format!("告警 · {}", names.join("、")));
            }
            let clear = ui.add_enabled(
                self.can_clear_fault(),
                egui::Button::new("清除故障").small(),
            );
            self.control("clear_fault", &clear);
            if clear.clicked() {
                self.operation_pending = true;
                self.send(Command::ClearFault);
            }
            if self.operation_pending {
                widgets::hint(ui, "等待设备确认");
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn names_preserve_multiple_and_unknown_fault_bits() {
        let text = fault_names(1 | (1 << 6) | (1 << 31), 1, 0x00010604);
        assert!(text.contains("过流") && text.contains("CAN断连") && text.contains("80000000"));
        assert_eq!(fault_names(0, 0, 0), "无故障");
        assert_eq!(fault_names(1 << 16, 1, 0x00010604), "电机绕组热保护");
        assert_eq!(fault_names(1 << 16, 2, 0x00010902), "电机绕组热保护");
        assert_eq!(fault_names(1 << 16, 2, 0x00010a00), "母线过流");
        assert_eq!(fault_names(1 << 16, 0, 0x00010b00), "故障编码版本未知");
        assert_eq!(fault_names(1 << 16, 2, 0), "故障编码版本未知");
        assert_eq!(fault_names(1 << 16, 2, 0x0100_0000), "故障编码版本未知");
    }
    #[test]
    fn calibration_details_replace_only_the_matching_group() {
        for (bit, group, name) in [
            (18, 14, "电流零偏校准故障"),
            (19, 15, "相电阻辨识故障"),
            (20, 15, "相电感辨识故障"),
            (21, 15, "摩擦辨识故障"),
            (22, 14, "齿槽补偿标定故障"),
            (23, 14, "线性Hall标定故障"),
            (24, 14, "标定结果保存故障"),
            (25, 14, "标定超速"),
        ] {
            assert_eq!(fault_names((1 << bit) | (1 << group), 1, 0x00010604), name);
            assert_eq!(fault_names(1 << bit, 2, 0x00010b00), name);
        }
        assert_eq!(fault_names(1 << 14, 1, 0x00010604), "校零/标定");
        assert_eq!(fault_names(1 << 15, 2, 0x00010a03), "辨识故障");
        let bits = (1 << 12) | (1 << 14) | (1 << 15) | (1 << 18) | (1 << 24) | (1 << 26);
        assert_eq!(
            fault_names(bits, 1, 0x00010604),
            "传感器或其他故障、辨识故障、电流零偏校准故障、标定结果保存故障、未知位0x04000000"
        );
        let text = fault_names(bits | (1 << 19), 2, 0x00010a03);
        assert!(text.contains("相电阻辨识故障") && !text.contains("、辨识故障"));
    }

    #[test]
    fn independent_fault_bits_use_the_new_hardware_version_thresholds() {
        for (hardware, old, new) in [(1, 0x00010604, 0x00010700), (2, 0x00010a03, 0x00010b00)] {
            let bits = (1 << 9) | (1 << 10) | (1 << 14) | (1 << 23);
            assert_eq!(fault_names(bits, hardware, old), "参数非法、线性Hall标定故障");
            assert_eq!(
                fault_names(bits, hardware, new),
                "控制执行异常、参数非法、电机绕组热保护、线性Hall标定故障"
            );
            assert_eq!(
                fault_names(0xf4008000, hardware, new),
                "快采样持续停滞、电气测量持续无效、外环持续延迟、未知内部故障、未知位0x60000000"
            );
        }
    }

    #[test]
    fn retired_faults_remain_decodable_only_before_retirement() {
        for (hardware, old, new) in [(1, 0x00010700, 0x00010701), (2, 0x00010b00, 0x00010b01)] {
            for (bit, name) in [
                (4, "MCU过温"),
                (7, "极对数非法"),
                (11, "温度传感器故障"),
                (14, "电机绕组热保护"),
                (28, "外环持续延迟"),
            ] {
                assert_eq!(fault_names(1 << bit, hardware, old), name);
                assert_eq!(
                    fault_names(1 << bit, hardware, new),
                    format!("未知位0x{:08X}", 1u32 << bit)
                );
            }
            assert_eq!(
                fault_names(0xD0804891, hardware, new),
                "过流、线性Hall标定故障、未知内部故障、未知位0x50004890"
            );
        }
    }

    #[test]
    fn v22_retirement_preserves_history_and_does_not_reuse_bits() {
        for (hardware, old, new) in [(1, 0x00010701, 0x00010800), (2, 0x00010b01, 0x00010c00)] {
            for (bit, name) in [(3, "电压模式电流超限"), (12, "自检超时"), (26, "电气测量持续无效")] {
                assert_eq!(fault_names(1 << bit, hardware, old), name);
                assert_eq!(fault_names(1 << bit, hardware, new), format!("未知位0x{:08X}", 1u32 << bit));
            }
            assert_eq!(fault_names(0x94005899, hardware, new), "过流、未知内部故障、未知位0x14005898");
            assert_eq!(fault_names(1 << 13, hardware, new), "编码器未标定");
        }
    }

    #[test]
    fn v23_fast_sample_bit_is_reserved_without_disturbing_v22() {
        for (hardware, old, new) in [(1, 0x00010800, 0x00010801), (2, 0x00010c00, 0x00010c01)] {
            assert_eq!(fault_names(1 << 15, hardware, old), "快采样持续停滞");
            assert_eq!(
                fault_names(0x9400d899, hardware, new),
                "过流、未知内部故障、未知位0x1400D898"
            );
        }
    }

    #[test]
    fn v24_retires_control_and_ntc_faults_but_keeps_ntc_overtemperature() {
        for (hardware, old, new) in [(1, 0x00010801, 0x00010802), (2, 0x00010c01, 0x00010c02)] {
            assert_eq!(fault_names(0x08000200, hardware, old), "控制执行异常、电机NTC持续无效或过期");
            assert_eq!(
                fault_names(0x9c00da99, hardware, new),
                "过流、未知内部故障、未知位0x1C00DA98"
            );
            assert_eq!(fault_names(1 << 17, hardware, new), "电机NTC过温");
        }
    }

    #[test]
    fn stale_preview_and_disconnected_cannot_clear_faults() {
        let mut app = HostApp::disconnected(Target::bundled().unwrap(), None);
        app.snapshot.faults = 1;
        assert!(!app.can_clear_fault());
        app.connected = true;
        assert!(!app.can_clear_fault());
        app.fixture_mode = true;
        assert!(!app.can_clear_fault());
    }
}
