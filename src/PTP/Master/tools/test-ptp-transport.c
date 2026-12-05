/* Host packet tests: cc -Wall -Wextra -Werror test-ptp-transport.c -o test-ptp-transport
 * Run the resulting executable; zero means success, otherwise the failed line. */
#include "../main/ptp_transport.h"

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

int main(void)
{
    uint8_t frame[128] = {0}, bad[128] = {0}, payload[44] = {0};
    size_t offset = 0, len = 0;
    uint32_t source;
    memcpy(&source, "\xc0\xa8\x01\x02", 4);
    payload[0] = 1; /* Delay_Req */
    payload[1] = 2;
    payload[3] = sizeof(payload);
    ptp_ipv4_build(frame, payload, sizeof(payload), source);
    CHECK(ptp_ipv4_parse(frame, 86, &offset, &len));
    CHECK(offset == 42 && len == 44);
    CHECK(ptp_read_be16(frame + 34) == 319);
    CHECK(!memcmp(frame + 26, "\xc0\xa8\x01\x02", 4));
    for (size_t i = 0; i < 86; i++) CHECK(!ptp_ipv4_parse(frame, i, &offset, &len));
    CHECK(ptp_ipv4_parse(frame, sizeof(frame), &offset, &len)); /* Ethernet padding */
    memcpy(bad, frame, sizeof(frame));
    bad[36] = 0; bad[37] = 123; /* Unrelated UDP port */
    CHECK(!ptp_ipv4_parse(bad, 86, &offset, &len));
    memcpy(bad, frame, sizeof(frame));
    bad[23] = 6; /* TCP */
    CHECK(!ptp_ipv4_parse(bad, 86, &offset, &len));
    memcpy(bad, frame, sizeof(frame));
    bad[20] = 0x20; /* Fragment, with a valid IP checksum */
    bad[24] = bad[25] = 0;
    ptp_write_be16(bad + 24, ptp_ip_checksum(bad + 14, 20));
    CHECK(!ptp_ipv4_parse(bad, 86, &offset, &len));
    memcpy(bad, frame, sizeof(frame));
    bad[14] = 0x4f; /* Header extends beyond IP length */
    CHECK(!ptp_ipv4_parse(bad, 86, &offset, &len));
    memcpy(bad, frame, sizeof(frame));
    bad[45] = 100; /* PTP message extends past UDP payload */
    CHECK(!ptp_ipv4_parse(bad, 86, &offset, &len));
    memcpy(bad, frame, sizeof(frame));
    bad[40] = 1; /* Invalid nonzero UDP checksum */
    CHECK(!ptp_ipv4_parse(bad, 86, &offset, &len));
    payload[0] = 0xb; /* Announce uses general port */
    ptp_ipv4_build(frame, payload, sizeof(payload), source);
    CHECK(ptp_read_be16(frame + 36) == 320);
    CHECK(ptp_ipv4_parse(frame, 86, &offset, &len));
    return 0;
}
