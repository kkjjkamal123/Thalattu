// Copy to arduino_secrets.h (git-ignored) and fill in.
#define SECRET_SSID "your-wifi"
#define SECRET_PASS "your-password"
// Alerts are an HTTPS POST of plain text, e.g. to ntfy.sh: install the ntfy app and subscribe to the same
// topic. Topic names are public, so pick a long random one.
#define ALERT_HOST "ntfy.sh"
#define ALERT_PATH "/thalattu-change-this-to-something-random"
