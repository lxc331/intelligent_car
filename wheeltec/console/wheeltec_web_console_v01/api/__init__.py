"""Generic Business API Layer (Layer 2).

Vehicle-agnostic REST + SSE business service and HTTP server. Depends only on
the `VehicleAdapter` protocol so future unified upper-computer hosts can mount
this API or plug in multiple robot vendor adapters cleanly.
"""
