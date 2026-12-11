/**
 * @file    cancfg.h
 * @brief   Partition identity shared by the early bootloader and CAN updater.
 *
 * Locates the provisioning data by table label/type rather than a fixed address,
 * so every supported layout (node-4MB, node-16MB, idu-16MB) uses the same readers.
 * The CSVs own its location.
 *
 * Not here:     What the partition holds: the DFU config block at 0x00 (dfu_config.h), the
 *               board profile at 0x50 (board_profile.h) and the unit serial record at 0x100
 *               (serial_record.h; read by the updater and apps, not by the bootloader).
 *
 * @see     main/main.c, bootloader_components/main/boot.c, board_profile.h
 */
#ifndef UPDATER_CANCFG_H
#define UPDATER_CANCFG_H

#define CAN_CFG_PARTITION_LABEL   "cancfg"
#define CAN_CFG_PARTITION_SUBTYPE 0x40u

#endif
