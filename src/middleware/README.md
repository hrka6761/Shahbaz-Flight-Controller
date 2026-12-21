# Middleware

The middleware layer contains the typed uORB message bus, cooperative work queues, and shared module lifecycle. Its core headers use fixed storage and injected platform synchronization so logic can be compiled independently of ESP-IDF. See each component README for ownership, timing, and thread-safety contracts.
