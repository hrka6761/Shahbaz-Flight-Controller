# Wi-Fi Link Core

The host-testable core tracks one authenticated control owner, enforces per-session monotonic sequence numbers through an injected `Authenticator`, records authenticated heartbeat age, and classifies RSSI with configurable thresholds. A second Wi-Fi client may connect at transport level but cannot control while another session owns control. Critical RSSI is status only and does not trigger landing.

No cryptographic algorithm or key exchange is implemented here. Production must inject a reviewed keyed authenticator and coordinate packet canonicalization, tag format, nonce/session establishment, and authenticated handshake with the app. CRC-16 alone is not authentication. Telemetry payload framing and actual SoftAP/UDP transport integration remain outstanding.
