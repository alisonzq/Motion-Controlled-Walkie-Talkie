/*
 * wifi_link.c
 *
 * Audio link between the two walkie-talkie boards over Wi-Fi (UDP).
 * See wifi_link.h for how to use it.
 *
 * Sockets on the Wi-Fi module:
 *   socket 0 : UDP client, sends to PEER_IP:PEER_PORT, from local port WIFI_LINK_TX_LOCAL_PORT
 *   socket 1 : UDP server, receives on UDP_PORT
 *
 * Stopping the UDP server takes ~500 ms in the module, which would delay every switch to TX.
 * So the server stays open the whole time: switching to TX only opens the client, and packets
 * that arrive while we talk are thrown away (flushed) when we switch back to RX.
 * If the module refuses both sockets at once, we fall back to stopping the server first.
 *
 * Note: es_wifi.c has two local fixes that UDP depends on (remote IP/port for UDP clients,
 * P5=1 for UDP servers). Keep them if the driver files are replaced.
 */
#include "wifi_link.h"
#include "wifi.h"
#include "main.h" // HAL_GetTick
#include <string.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h" // WIFI_SSID, WIFI_PASSWORD, PEER_IP, UDP_PORT, PEER_PORT - not in git
#else
#error "Missing Core/Inc/wifi_secrets.h: copy wifi_secrets_template.h to wifi_secrets.h and fill it in."
#endif

#ifndef PEER_IP
#error "Add  #define PEER_IP {a, b, c, d}  (the other board's IP) to Core/Inc/wifi_secrets.h"
#endif
#ifndef UDP_PORT
#define UDP_PORT 5000 // port this board listens on
#endif
#ifndef PEER_PORT
#define PEER_PORT 5001 // port the other side listens on
#endif

#define WIFI_LINK_TX_SOCKET 0
#define WIFI_LINK_RX_SOCKET 1
#define WIFI_LINK_TX_LOCAL_PORT 5002 // the module rejects local port 0 for UDP; keep it different from UDP_PORT/PEER_PORT
#define WIFI_LINK_SEND_TIMEOUT 100 // ms
#define WIFI_LINK_RESTART_GAP 1000 // a sequence jump this big means the sender restarted, not loss
#define WIFI_LINK_FLUSH_MAX_MS 150 // a flush stops after this long even if packets keep coming

//what goes over the air: 4-byte header + audio, 324 bytes in total.
typedef struct __attribute__((packed)) {
  uint16_t seq; // packet counter, to detect lost packets
  uint16_t nsamples; // samples in this packet
  int16_t samples[WIFI_LINK_FRAME_SAMPLES]; // audio
} AudioPacket;

static AudioPacket tx_pkt;
static AudioPacket rx_pkt;
static WifiLinkStats stats;
static uint16_t tx_seq;
static int32_t rx_expected = -1; // next sequence number expected, -1 = none yet
static uint8_t my_ip[4];
static uint8_t peer_ip[4] = PEER_IP; // where TX mode sends
static WifiLinkMode mode = WIFI_LINK_MODE_RX;
static int rx_open = 0; // UDP server (socket 1) is running
static int tx_open = 0; // UDP client (socket 0) is open

static WifiLinkStatus open_tx(void)
{
  if (WIFI_OpenClientConnection(WIFI_LINK_TX_SOCKET, WIFI_UDP_PROTOCOL, "wl_tx", peer_ip, PEER_PORT, WIFI_LINK_TX_LOCAL_PORT) != WIFI_STATUS_OK) {
    return WIFI_LINK_ERR_TX_OPEN;
  }
  tx_open = 1;
  return WIFI_LINK_OK;
}

static WifiLinkStatus close_tx(void)
{
  if (WIFI_CloseClientConnection(WIFI_LINK_TX_SOCKET) != WIFI_STATUS_OK) {
    return WIFI_LINK_ERR_CLOSE;
  }
  tx_open = 0;
  return WIFI_LINK_OK;
}

static WifiLinkStatus open_rx(void)
{
  if (WIFI_StartServer(WIFI_LINK_RX_SOCKET, WIFI_UDP_PROTOCOL, 1, "wl_rx", UDP_PORT) != WIFI_STATUS_OK) {
    return WIFI_LINK_ERR_RX_OPEN;
  }
  rx_open = 1;
  rx_expected = -1; // new listening session: don't count the gap as loss
  return WIFI_LINK_OK;
}

static WifiLinkStatus close_rx(void)
{
  if (WIFI_StopServer(WIFI_LINK_RX_SOCKET) != WIFI_STATUS_OK) {
    return WIFI_LINK_ERR_CLOSE;
  }
  rx_open = 0;
  return WIFI_LINK_OK;
}

// Start the module, join the hotspot and start in RX mode. Call once at startup.
WifiLinkStatus wifi_link_init(void)
{
  // also used to recover a stuck module: forget the sockets of the previous session
  tx_open = 0;
  rx_open = 0;
  rx_expected = -1;

  if (WIFI_Init() != WIFI_STATUS_OK) { // resets the module
    return WIFI_LINK_ERR_INIT;
  }
  if (WIFI_Connect(WIFI_SSID, WIFI_PASSWORD, WIFI_ECN_WPA2_PSK) != WIFI_STATUS_OK) {
    return WIFI_LINK_ERR_CONNECT;
  }
  WIFI_GetIP_Address(my_ip, sizeof my_ip);

  wifi_link_reset_stats();
  mode = WIFI_LINK_MODE_RX;
  return open_rx(); // start listening
}

// Switch between RX and TX (takes a few ms; call when the button changes state).
WifiLinkStatus wifi_link_set_mode(WifiLinkMode new_mode)
{
  WifiLinkStatus s = WIFI_LINK_OK;

  if (new_mode == WIFI_LINK_MODE_TX) {
    if (!tx_open) {
      s = open_tx(); // fast path: the server stays open
      if (s != WIFI_LINK_OK && rx_open) { // module refused both at once: stop the server first
        s = close_rx();
        if (s != WIFI_LINK_OK) {
          return s;
        }
        s = open_tx();
      }
    }
  } else {
    if (tx_open) {
      s = close_tx();
      if (s != WIFI_LINK_OK) {
        return s;
      }
    }
    if (rx_open) {
      mode = WIFI_LINK_MODE_RX;
      wifi_link_flush(); // drop what piled up while we were sending
    } else {
      s = open_rx();
    }
  }

  if (s == WIFI_LINK_OK) {
    mode = new_mode;
  }
  return s;
}

WifiLinkMode wifi_link_get_mode(void)
{
  return mode;
}

// TX mode only: send one frame of WIFI_LINK_FRAME_SAMPLES samples.
int wifi_link_send_frame(const int16_t *samples)
{
  uint16_t sent_len = 0;

  if (mode != WIFI_LINK_MODE_TX || !tx_open) {
    return 0;
  }

  tx_pkt.seq = tx_seq++;
  tx_pkt.nsamples = WIFI_LINK_FRAME_SAMPLES;
  memcpy(tx_pkt.samples, samples, sizeof tx_pkt.samples);

  if (WIFI_SendData(WIFI_LINK_TX_SOCKET, (uint8_t *)&tx_pkt, sizeof tx_pkt, &sent_len, WIFI_LINK_SEND_TIMEOUT) != WIFI_STATUS_OK || sent_len != sizeof tx_pkt) {
    stats.send_errors++;
    return 0;
  }
  stats.sent++;

  //drain what arrived in receive socket to prevent overflow if both boards are transmitting.
  if (rx_open) {
    uint16_t rx_len;
    for (int i = 0; i < 2; i++) {
      if (WIFI_ReceiveData(WIFI_LINK_RX_SOCKET, (uint8_t *)&rx_pkt, sizeof rx_pkt, &rx_len, 1) != WIFI_STATUS_OK || rx_len == 0) {
        break;
      }
      stats.overheard++;
    }
  }
  return 1;
}

/* RX mode only: wait up to timeout_ms for one frame. Returns 1 and fills samples
   (WIFI_LINK_FRAME_SAMPLES values) if a frame arrived, 0 otherwise.*/
int wifi_link_poll(int16_t *samples, uint32_t timeout_ms)
{
  uint16_t rx_len = 0;

  if (mode != WIFI_LINK_MODE_RX || !rx_open) {
    return 0;
  }
  if (timeout_ms == 0) {
    timeout_ms = 1; // the module needs at least 1 ms
  }

  if (WIFI_ReceiveData(WIFI_LINK_RX_SOCKET, (uint8_t *)&rx_pkt, sizeof rx_pkt, &rx_len, timeout_ms) != WIFI_STATUS_OK || rx_len == 0) {
    return 0; // nothing arrived
  }
  if (rx_len != sizeof rx_pkt || rx_pkt.nsamples != WIFI_LINK_FRAME_SAMPLES) {
    stats.bad++; // not one of our packets
    return 0;
  }

  // Loss detection from the sequence number
  if (rx_expected >= 0 && rx_pkt.seq != (uint16_t)rx_expected) {
    uint16_t gap = (uint16_t)(rx_pkt.seq - (uint16_t)rx_expected);
    if (gap > WIFI_LINK_RESTART_GAP) {
      stats.restarts++; // the other board restarted: not real loss
    } else {
      stats.lost += gap;
    }
  }
  rx_expected = (uint16_t)(rx_pkt.seq + 1);

  stats.received++;
  memcpy(samples, rx_pkt.samples, sizeof rx_pkt.samples);
  return 1;
}

// RX mode only: throw away packets waiting in the module.
void wifi_link_flush(void)
{
  uint16_t rx_len;

  if (mode != WIFI_LINK_MODE_RX || !rx_open) {
    return;
  }
  // Read and throw away until the queue is empty (or the time limit is reached, so a sender that never stops cannot keep us here forever).
  uint32_t start = HAL_GetTick();
  while (HAL_GetTick() - start < WIFI_LINK_FLUSH_MAX_MS) {
    if (WIFI_ReceiveData(WIFI_LINK_RX_SOCKET, (uint8_t *)&rx_pkt, sizeof rx_pkt, &rx_len, 1) != WIFI_STATUS_OK || rx_len == 0) {
      break; // queue is empty
    }
    stats.flushed++;
  }
  rx_expected = -1; // don't count the thrown-away packets as lost
}

// Counters for testing and the report.
void wifi_link_get_stats(WifiLinkStats *out)
{
  *out = stats;
}

void wifi_link_reset_stats(void)
{
  memset(&stats, 0, sizeof stats);
}

//This board's IP address (valid after wifi_link_init)
void wifi_link_get_ip(uint8_t ip[4])
{
  memcpy(ip, my_ip, sizeof my_ip);
}

//the other board's IP (PEER_IP).
void wifi_link_get_peer_ip(uint8_t ip[4])
{
  memcpy(ip, peer_ip, sizeof peer_ip);
}

//The wifi module's reply to the last command, useful after an error.
const char *wifi_link_last_error(void)
{
  return WIFI_GetLastResponse();
}
