/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * socrates_net_bridge.h - In-kernel zero-copy data + WWAN control bridge between
 * SocratesModem.sys (MPSS/QMI/IPA v5.5) and SocratesNet.sys (NDIS 6.30 WirelessWan
 * miniport) over \Callback\SocratesModemNet.
 */
#ifndef SOCRATES_NET_BRIDGE_H
#define SOCRATES_NET_BRIDGE_H

#include <stdint.h>

#define SOCRATES_NET_CALLBACK_NAME  L"\\Callback\\SocratesModemNet"
#define SOCRATES_NET_BRIDGE_MAGIC   0x534E455Au /* 'SNEZ' v6 with SMS + real MSISDN bridge */

#define SOCRATES_MSISDN_LEN         32u

#define SOCRATES_NET_OP_ATTACH      1u /* SocratesNet -> SocratesModem: attach & query TX/CTRL fn */
#define SOCRATES_NET_OP_DETACH      2u /* SocratesNet -> SocratesModem: detach RX fn */
#define SOCRATES_NET_OP_MODEM_UP    3u /* SocratesModem -> SocratesNet: modem ready */
#define SOCRATES_NET_OP_MODEM_DOWN  4u /* SocratesModem -> SocratesNet: modem unloading */

#define SOCRATES_WWAN_CMD_QUERY_STATE  1u /* Fill current modem/SIM/NAS/RF/WDS state */
#define SOCRATES_WWAN_CMD_CONNECT      2u /* Run IPA+DPM+WDA+WDS dial and return IP/GW/DNS/MTU */
#define SOCRATES_WWAN_CMD_DISCONNECT   3u /* Run WDS_STOP_NETWORK_INTERFACE cleanly */
#define SOCRATES_WWAN_CMD_SET_RADIO    4u /* Set SW radio_sw_on (0=off+disconnect, 1=on) */
#define SOCRATES_WWAN_CMD_SELECT_SLOT  5u /* Switch active SIM slot (IN: state->active_slot_idx 0/1) */

typedef struct _SOCRATES_WWAN_STATE {
    uint32_t modem_online;   /* 1 if MPSS state >= ONLINE (1/2) */
    uint32_t sim_ready;      /* 1 if USIM app_state == 7 */
    uint32_t registered;     /* 1 if NAS reg == 1 */
    uint32_t ps_attached;    /* 1 if NAS ps == 1 */
    uint32_t radio_sw_on;    /* 1 if SW radio is ON */
    uint32_t data_connected; /* 1 if WDS IPv4 call is active */
    uint32_t mcc;            /* e.g. 460 */
    uint32_t mnc;            /* e.g. 1 */
    uint32_t rat;            /* 12 = 5G NR, 8 = LTE, 5 = UMTS */
    int32_t  rsrp_dbm;       /* e.g. -85 dBm */
    int32_t  snr_x10;        /* e.g. 220 (22.0 dB) */
    uint32_t ipv4;           /* host-order IPv4 (byte3.byte2.byte1.byte0) */
    uint32_t mask;           /* host-order subnet mask */
    uint32_t gw;             /* host-order gateway */
    uint32_t dns1;           /* host-order primary DNS */
    uint32_t dns2;           /* host-order secondary DNS */
    uint32_t mtu;            /* e.g. 1432 */
    char     home_name[32];  /* e.g. "UNICOM" */
    char     fw_rev[32];     /* e.g. "MPSS.DE.3.0.c1" */
    char     apn[64];        /* IN for CONNECT (optional) */
    uint32_t num_slots;      /* Physical SIM slot count (2 on socrates) */
    uint32_t active_slot_idx;/* 0 = SIM 1, 1 = SIM 2 (IN for SELECT_SLOT, OUT for QUERY) */
    uint32_t slot_present[2];/* 1 if SIM physically present in slot 0 / slot 1 */
    uint32_t slot_ready[2];  /* 1 if USIM present & app detected/ready in slot 0 / slot 1 */
    char     slot_carrier[2][16]; /* Zero-PII ASCII: "CMCC"/"CUCC"/"CTCC"/"CBN"/"ABSENT"/"UNKNOWN" */
    char     msisdn[SOCRATES_MSISDN_LEN]; /* Real SIM MSISDN (ASCII, optional leading '+'); empty if unavailable.
                                           * Reported to Windows via MBIM SubscriberReadyStatus; never logged. */
} SOCRATES_WWAN_STATE;

/* ============================================================================
 * SMS bridge (SocratesNet MBIM SMS <-> SocratesModem QMI WMS)
 * ========================================================================== */
#define SOCRATES_SMS_MAX_PDU       340u
#define SOCRATES_SMS_MAX_SMSC      40u
#define SOCRATES_SMS_MAX_RECORDS   4u
#define SOCRATES_SMS_MAX_EVENTS    8u

#define SOCRATES_SMS_OP_QUERY_CONFIG   1u
#define SOCRATES_SMS_OP_SET_CONFIG     2u
#define SOCRATES_SMS_OP_READ           3u
#define SOCRATES_SMS_OP_SEND           4u
#define SOCRATES_SMS_OP_DELETE         5u
#define SOCRATES_SMS_OP_STORE_STATUS   6u
#define SOCRATES_SMS_OP_POLL_EVENTS    7u

#define SOCRATES_SMS_STATUS_OK         0u
#define SOCRATES_SMS_STATUS_INVALID    1u
#define SOCRATES_SMS_STATUS_NOSVC      2u
#define SOCRATES_SMS_STATUS_FAIL       3u
#define SOCRATES_SMS_STATUS_NOTREADY   4u
#define SOCRATES_SMS_STATUS_READFAIL   5u

/* Values below intentionally match MBIM SMS format/flag/status encodings. */
#define SOCRATES_SMS_FORMAT_PDU    0u
#define SOCRATES_SMS_FLAG_ALL      0u
#define SOCRATES_SMS_FLAG_INDEX    1u
#define SOCRATES_SMS_FLAG_NEW      2u
#define SOCRATES_SMS_FLAG_OLD      3u
#define SOCRATES_SMS_FLAG_SENT     4u
#define SOCRATES_SMS_FLAG_DRAFT    5u

#define SOCRATES_SMS_MSG_NEW       0u
#define SOCRATES_SMS_MSG_OLD       1u
#define SOCRATES_SMS_MSG_DRAFT     2u
#define SOCRATES_SMS_MSG_SENT      3u

#define SOCRATES_SMS_STORE_FULL    0x01u
#define SOCRATES_SMS_STORE_NEW     0x02u

#define SOCRATES_SMS_EVT_READ      1u
#define SOCRATES_SMS_EVT_STORE     2u

typedef struct _SOCRATES_SMS_RECORD {
    uint32_t Index;       /* 1-based storage index (MBIM MessageIndex) */
    uint32_t Status;      /* SOCRATES_SMS_MSG_* */
    uint32_t PduLen;
    uint8_t  Pdu[SOCRATES_SMS_MAX_PDU];
} SOCRATES_SMS_RECORD;

typedef struct _SOCRATES_SMS_EVENT {
    uint32_t Kind;        /* SOCRATES_SMS_EVT_* */
    uint32_t Index;       /* 1-based storage index, or 0 for direct-transfer MT */
    uint32_t Status;      /* message status (READ) or store flag (STORE) */
    uint32_t PduLen;
    uint8_t  Pdu[SOCRATES_SMS_MAX_PDU];
} SOCRATES_SMS_EVENT;

typedef struct _SOCRATES_SMS_XFER {
    uint32_t Op;              /* SOCRATES_SMS_OP_* */
    uint32_t Status;          /* SOCRATES_SMS_STATUS_* */
    uint32_t Format;          /* PDU (0) */
    uint32_t Flag;            /* SOCRATES_SMS_FLAG_* (READ/DELETE) */
    uint32_t Index;           /* 1-based for FLAG_INDEX */
    uint32_t Count;           /* READ: output records */
    uint32_t MessageReference;/* SEND: output QMI message id */
    uint32_t StoreFlag;       /* STORE_STATUS: SOCRATES_SMS_STORE_* */
    uint32_t StorageState;    /* 0=NotInitialized, 1=Initialized */
    uint32_t MaxMessageCount;
    uint32_t PduLen;          /* SEND input */
    uint8_t  Pdu[SOCRATES_SMS_MAX_PDU];
    char     Smsc[SOCRATES_SMS_MAX_SMSC]; /* ASCII, optionally '+' prefixed */

    SOCRATES_SMS_RECORD Records[SOCRATES_SMS_MAX_RECORDS];
    uint32_t EventCount;
    SOCRATES_SMS_EVENT Events[SOCRATES_SMS_MAX_EVENTS];
} SOCRATES_SMS_XFER;

/* Returns 1 on TX queued, 0 on drop/not-ready. Safe at IRQL <= DISPATCH_LEVEL. */
typedef int  (*SOCRATES_MODEM_TX_FN)(void *modem_ctx, uint8_t mux_id, const uint8_t *ip_pkt, uint32_t ip_len);

/* Called by SocratesNet at PASSIVE_LEVEL for WWAN control plane. Returns 1 on success, 0 on failure. */
typedef int  (*SOCRATES_MODEM_CTRL_FN)(void *modem_ctx, uint32_t cmd, SOCRATES_WWAN_STATE *state);

/* Called by SocratesNet at PASSIVE_LEVEL for MBIM SMS <-> QMI WMS. Returns 1 if handled. */
typedef int  (*SOCRATES_MODEM_SMS_FN)(void *modem_ctx, SOCRATES_SMS_XFER *xfer);

/* Called by SocratesModem at PASSIVE_LEVEL with raw IPv4/IPv6 packet. */
typedef void (*SOCRATES_NET_RX_FN)(void *net_ctx, uint8_t mux_id, const uint8_t *ip_pkt, uint32_t ip_len);

typedef struct _SOCRATES_NET_BRIDGE_MSG {
    uint32_t               magic;
    uint32_t               op;
    /* Filled by SocratesNet on ATTACH/DETACH */
    SOCRATES_NET_RX_FN     rx_fn;
    void                  *net_ctx;
    /* Filled by SocratesModem on ATTACH / MODEM_UP */
    SOCRATES_MODEM_TX_FN   tx_fn;
    SOCRATES_MODEM_CTRL_FN ctrl_fn;
    SOCRATES_MODEM_SMS_FN  sms_fn;
    void                  *modem_ctx;
    uint32_t               attached;
} SOCRATES_NET_BRIDGE_MSG;

#endif /* SOCRATES_NET_BRIDGE_H */
