#pragma once
/*
 * Pig-barn guard (돈사 지킴이) v3 - all tunable values in one place.
 * Values marked MEASURE are first guesses: measure on the model barn and update.
 */

/* ---------------- geometry (cm), box 40 x 60, see calibration drawing ---------------- */
#define BOX_X_CM            40.0f
#define BOX_Y_CM            60.0f
#define MIC1_X_CM           4.5f    /* audio channel 0 = mic_l (JE3) */
#define MIC1_Y_CM           4.0f
#define MIC2_X_CM           4.5f    /* audio channel 1 = mic_r (JE4) */
#define MIC2_Y_CM           56.5f
#define MIC3_X_CM           37.5f   /* audio channel 2 = mic_b (JE7) */
#define MIC3_Y_CM           30.0f
#define MIC_Z_CM            40.0f
#define SOURCE_Z_CM         3.0f    /* MEASURE: speaker height inside the pig model */

/* camera image -> box: the 80x60 grid is mapped linearly onto the box.
 * Grid x (0..79) -> box x, grid y (0..59) -> box y. Swap/flip here if the camera is rotated. */
#define CAM_FLIP_X          0
#define CAM_FLIP_Y          0

/* ---------------- audio ---------------- */
#define AUDIO_FRAMES        256         /* frames per DMA block (PL packet size) */
#define AUDIO_HZ            15943.0f    /* 100 MHz / (2*49*64) */
#define CNN_THRESHOLD       0.30f       /* teammate ZONE6 build (board-checked) */
#define CNN_CONTINUOUS      1           /* 1: back-to-back windows (load), 0: start a window on loud onset */
#define ONSET_LEVEL         60000       /* 24-bit peak that starts a window when CNN_CONTINUOUS = 0, MEASURE */
#define ZONE_MIN_PEAK       16000       /* 24-bit peak of the chosen mic, below: LOW_PEAK (ZONE6 value) */
#define ZONE_MIN_SCORE      0.18f       /* best zone score below: WEAK */
#define ZONE_MIN_GAP        0.035f      /* best - second below: CLOSE */
#define SOUND_LEVEL         16000       /* 24-bit peak that counts as "fan/animal sound present" */
#define CNN_SLOTS           1           /* counting semaphore: windows that may wait for the CNN */
#define COUGH_PER_MIN       2           /* disease suspicion: coughs in one zone within COUGH_WINDOW_MS */
#define COUGH_WINDOW_MS     15000u      /* 2026-12-15 student: 15 s (was 60 s) */
#define DISEASE_HOLD_MS     30000u      /* 2026-12-15 student: disease alarm stays 30 s (was 60 s) */
#define COUGH_MATCH_CM      20.0f       /* cough position -> nearest pig must be closer than this */

/* ---------------- camera ---------------- */
#define CAM_BYTES           16384       /* PL robust mode output: one byte per 8 FIFO bytes */
#define CAM_RCK_HALF        5           /* FIFO read clock half period: 5 -> 10 MHz */
#define CAM_ENABLE_AT_BOOT  0           /* 1 = camera runs at boot ('v' toggles at run time) */
#define HDMI_ENABLE         0      /* 0 = never touch displayctl (freeze test B1) */
#define CAM_PERIOD_MS       100         /* video task pause (load knob); v4.4: back to 100 (v4.3 30 froze the picture on the board) */
#define CAM_QUALITY_DEFAULT 0           /* v4.4: image-quality preset off at boot ('q' turns it on); v4.3 had it on */
#define VISION_MIN_MS       500         /* v4.3: run vision.c at most every 500 ms (~2/s as before); frames in between only go to the viewer */
#define CAM_STATS_MS        5000        /* v4.3: camera stage times to the event list every 5 s while the camera runs */
/* v4: with the DDR on (run_ddr.tcl) the camera is read as a full frame (PL full mode, no 8-byte
 * average) into the DDR; the 16 KB 8-byte-mean buffer for vision.c is computed from it in software
 * (same arithmetic as the PL robust mode), and the raw frame is sent to the viewer, which builds the
 * 320x240 grey image. Without the DDR the v3 path (PL robust mode into OCM) is used. */
#define CAM_FULL_BYTES      153600      /* 320 x 240 x 2 (YUV422) FIFO bytes, PL FRAME_BYTES */
#define CAM_SNAP_BYTES      (CAM_FULL_BYTES / 4)   /* v4.1: frame to the viewer = 4-byte means (38,400 B) */
#define CAM_RAW_CHUNK       4096        /* bytes per 'Y' frame to the viewer (viewer limit 6000) */
#define CONSOLE_BAUD        4000000     /* PS UART1 to the viewer: 100 MHz / (5 * 5), exact; verified on the board 2026-12-14 (v4.2 'u'); v4.1 2 M, v4.0 921600, v3 115200 */
#define CONSOLE_BAUD_ALT    2000000     /* 'u' key: fallback rate 100 MHz / (10 * 5) */
#define DS_IRQ_UART1        82          /* PS UART1 GIC ID: TX FIFO empty interrupt (v4.1 console) */
#define CAM_SPLIT_X100      33          /* % of a FIFO line taken by the left half of the image
                                           (colour bar: left 4 bars ~156 B of ~476 B). 50 = no drops */
#define GRID_W              80
#define GRID_H              60
#define COARSE_W            40
#define COARSE_H            30
#define MOTION_LEVEL        14          /* coarse-cell difference that counts as motion, MEASURE */
#define BLOB_LEVEL          22          /* difference from background that counts as a pig, MEASURE */
#define BLOB_MIN_CELLS      6           /* MEASURE: real pig size in 40x30 cells */
#define MAX_PIGS            5
#define IMMOBILE_MS         30000       /* 30 s without motion -> "pig down" */
#define SMOKE_ON            12          /* mean |frame - background| over the floor, MEASURE */
#define SMOKE_OFF           8
#define SMOKE_PERSIST       5           /* frames above SMOKE_ON before the flag is set */
#define BG_LEARN_SHIFT      5           /* background follows the image with weight 1/32 */

/* ---------------- gas (XADC, 12-bit raw) ---------------- */
/* gas: MQ-5 on the Uno A2, thresholds DS_MQ5_ON/OFF in mq5.h (484/427 ADC codes, MEASURE) */

/* ---------------- fire logic / links ---------------- */
#define REMOTE_TTL_MS       3000        /* flame / motor-hot state from Nucleo is valid this long */
#define RECHECK_MS          1000        /* fire suspicion re-check period */
#define ACK_MS              180
#define ACK_TRIES           3
#define HEARTBEAT_MS        500
#define REMINDER_MS         5000        /* alarm reminder to Uno until it is acknowledged */
#define LINK_TIMEOUT_MS     2000
#define FAN_SILENT_MS       2000        /* fan commanded on but no sound -> fan failure */
#define VENT_OFF_MS         30000       /* fan off for 30 s -> ventilation stop */
#define AIR_HOT_DECI        320         /* air temperature (0.1 C) that also means "ventilation needed" */

/* ---------------- reporting ---------------- */
#define STATUS_MS           2000        /* UART status line */
#define STATS_MS            10000       /* run-time stats and stack high-water marks */

/* ---------------------------------------------------------------- memory */
#define RTOS_HEAP_BYTES     26000       /* FreeRTOS heap_4: task stacks + objects */
#define RTOS_HEAP_SECTION   ".high_bss" /* high OCM 0xFFFF0000 (CPU only, no DMA) */

/* ---------------- v5 (2026-12-15): OV7670 without FIFO (fw/donsa_direct.bit) + pig number cards ----------------
 * camera_direct.v streams Y 320x240 (76,800 B) + a 16-byte trailer per request (ctl bit0 request, bit2 Y odd).
 * vision.c (pig blobs, immobile, camera smoke) is not run in v5 (student decision 2026-12-15).
 * label_find() (pig_digit_pkg2) reads the number cards every LABEL_PERIOD_MS in the video task. */
#define V5_CLKRC            0x07        /* sensor clock divider, as camdirect (verified on the board) */
#define V5_Y_BYTES          76800u      /* 320 x 240 */
#define V5_DMA_BYTES        (V5_Y_BYTES + 16u)
#define V5_DMA_MS           2500u       /* frame start wait + one frame at ~2 fps (camdirect) */
#define V5_MAGIC            0xCA3D1EC7u /* camera_direct.v trailer word 0 */
#define LABEL_PERIOD_MS     1000        /* label_find() at most this often */
#define LABEL_STALE_MS      3000        /* older card results are not used for a cough (student: 3 s) */

/* v5 (2026-12-15, student): camera orientation on the real box. The camera image shows the long side
 * (box Y, 60 cm) horizontally: M1 top-left, M2 top-right, M3 bottom middle. So image x (left -> right)
 * = box Y (M1 -> M2) and image y (top -> bottom) = box X (M1/M2 edge -> M3). Replaces CAM_FLIP_X/Y for
 * the cards (vision.c is not run in v5). Assumes the image covers the whole box floor [unverified]. */
#define V5_IMAGE_X_IS_BOX_Y 1
/* v5: fixed exposure (camdirect LOCK 2026-12-14 23:06: exp 0x01FD, gain 0x00). Key g: locked <-> auto;
 * locking again takes the exposure/gain the sensor has at that moment. */
#define V5_EXPOSURE         0x01FD      /* 16 bit: AECHH[5:0] AECH[7:0] COM1[1:0] */
#define V5_GAIN             0x00        /* GAIN register 0x00 (VREF[7:6] left as they are) */
#define V5_LOCK_AT_BOOT     1
