# Host platform backend

This directory contains Host-only implementations of platform contracts used by
unit tests and deterministic simulation. The HRT implementation uses
`std::chrono::steady_clock` and reports microseconds from an unspecified epoch.

No Host implementation is linked into the ESP32-S3 firmware target.
