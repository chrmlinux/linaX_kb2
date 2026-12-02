# LinaX(kb2) ― CardKB2（ESP32-C61）への Linux 6.18.35 移植

M5Stack Unit CardKB2 に搭載された ESP32-C61（RISC-V、SRAM 320 KB、PSRAM なし、フラッシュ 4 MB）へ Linux 6.18.35（NOMMU）をネイティブ移植したものです。シリアルコンソールから対話シェルが使えるところまで実機で動作しています。

- 解説記事：https://chrmlinux.github.io/linaLog/linax-kb2/
- Hackaday.io：https://hackaday.io/project/207514-linaxkb2-linux-61835-on-a-cardkb2-esp32-c61

## このリポジトリの内容

- `shim/` ― ESP-IDF v6.1 製ブートシム。カーネルのデータセグメントをフラッシュから SRAM へコピーしてカーネルへ跳びます。切り分け用の CLIC テストスイートとダンプ表示は Kconfig オプション `LINAX_SHIM_DEBUG`（既定は無効）の後ろにあります
- `tinyinit/` ― init を兼ねる自作の極小シェル（コマンドは help、echo、uname、mem、reboot）。フリースタンディングな FLAT バイナリで、リンクには `elf2flt_proc.ld` を使います
- `qemu_clic/` ― QEMU 8.2.2 へ追加した ESP32-C61 機械のソース（CLIC／INTMTX、SYSTIMER、USB Serial/JTAG、機械定義）。QEMU 本体の hw/intc、hw/timer、hw/char、hw/riscv へ配置し、target/riscv 側の CLIC 対応と合わせて使います
- `kernel/config` ― カーネル v113d の .config
- `kernel/esp32c61-cardkb2.dts` ― CardKB2 用デバイスツリー

## カーネル本体について

カーネルは Linux 6.18.35 に、ESP32-P4 向けの why2025-linux パッチ群を当て、C61 向けに変更したものです。変更の要点は、トラップ復帰の手動方式化、メモリ削減（不要サブシステムの除去、各種テーブル縮小、BUG テーブルのフラッシュ配置など）、XIP 構成での runtime_const の汎用実装への切り替え、USB ACM コンソールのポーリング受信とデータ有無ビットによる受信判定、LP ウォッチドッグによる再起動ハンドラです。

カーネルツリー全体（約 10 万ファイル）はこのリポジトリには入れていません。ツリー一式は `linax_kb2_code_v113d.zip` として別途配布しています（カーネルソース、シム、tinyinit、QEMU 実装、vmlinux と xipImage を収録）。

## ビルドの要点

- カーネル：buildroot の riscv32 ツールチェーンで `make ARCH=riscv CROSS_COMPILE=riscv32-buildroot-linux-uclibc-`。defconfig は使わず、`kernel/config` を .config として使います
- シム：ESP-IDF v6.1 で `idf.py build`。カーネルを再ビルドしたら、シム側のコピー定数（データセグメントの転送元・長さ・ゼロ化範囲）を vmlinux から再計算し、`shim/main/main.c` の copy_data_and_jump を更新する必要があります
- ルートファイルシステム：tinyinit を FLAT 化し、genromfs で romfs イメージ化します
- 結合イメージ：esptool merge-bin で 0x0 ブートローダ／0x8000 パーティション表／0x10000 シム／0x50000 xipImage／0x200000 rootfs を結合します（dio／4MB／80m）

## English summary

LinaX(kb2) is a native port of Linux 6.18.35 (NOMMU) to the ESP32-C61 in the M5Stack Unit CardKB2 (RISC-V, 320 KB SRAM, no PSRAM). It boots to an interactive shell on the serial console on real hardware. This repository contains the ESP-IDF boot shim, the hand-written tiny init/shell, the ESP32-C61 machine implementation for QEMU, and the kernel config and device tree. The full kernel tree is distributed separately as `linax_kb2_code_v113d.zip`.
