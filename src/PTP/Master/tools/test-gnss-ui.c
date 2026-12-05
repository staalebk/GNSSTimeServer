#include "../main/gnss_ui.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
int main(void)
{
    char *gsv[] = {"$GPGSV","1","1","1","01","45","180","40","8"};
    CHECK(gnss_ui_gsv_signal(gsv, 9) == 8);
    CHECK(gnss_ui_gsv_signal(gsv, 8) == 0); /* Legacy SNR is not an ID. */
    gsv[8] = "B";
    CHECK(gnss_ui_gsv_signal(gsv, 9) == 11);
    gsv[8] = "";
    CHECK(gnss_ui_gsv_signal(gsv, 9) == 0);
    gsv[8] = "17";
    CHECK(gnss_ui_gsv_signal(gsv, 9) == 0);
    CHECK(fabs(gnss_ui_coordinate("6007.5000", "N", 1) - 60.125) < 1e-9);
    CHECK(fabs(gnss_ui_coordinate("01030.0000", "W", 0) + 10.5) < 1e-9);
    CHECK(gnss_ui_coordinate("0000.0000", "S", 1) == 0);
    CHECK(gnss_ui_coordinate("18000.0000", "E", 0) == 180);
    CHECK(isnan(gnss_ui_coordinate("9000.1000", "N", 1)));
    CHECK(isnan(gnss_ui_coordinate("6060.0000", "N", 1)));
    CHECK(isnan(gnss_ui_coordinate("6000", "E", 1)));
    CHECK(isnan(gnss_ui_coordinate("", "N", 1)));
    CHECK(isnan(gnss_ui_coordinate("nan", "N", 1)));
    CHECK(isnan(gnss_ui_number("12oops")));
    CHECK(gnss_ui_number("0") == 0);
    CHECK(gnss_ui_number("-2.5") == -2.5);
    CHECK(gnss_ui_system(4, 3) == 2); /* GN + Galileo system ID. */
    CHECK(gnss_ui_system(4, -1) == -1); /* Ambiguous combined report. */
    CHECK(gnss_ui_system(4, 0) == -1); /* Do not guess QZSS mapping. */
    CHECK(gnss_ui_prn(0, 6) == 6 && gnss_ui_prn(3, 206) == 6);
    CHECK(gnss_ui_prn(3, 106) == 6 && gnss_ui_prn(3, 6) == 6);
    CHECK(gnss_ui_prn(1, 65) == 1 && gnss_ui_prn(2, 301) == 1);
    CHECK(gnss_ui_prn(0, 301) == -1); /* Never mix constellation namespaces. */
    CHECK(gnss_ui_prn(2, 999) == -1);
    return 0;
}
