# Security policy

Please report security issues privately through GitHub's **Report a
vulnerability** / Security advisory feature for this repository rather than
opening a public issue for an exploitable problem.

Include the affected version/commit, reproduction steps and impact. SDR Studio
parses untrusted IQ/audio and network input and loads native libraries; memory
safety, unsafe FFI/SDRplay handling, malformed input crashes and file/network
issues are in scope. Radio-frequency interference or regulatory matters are
not security vulnerabilities.

Do not include personal recordings, callsigns/locations, API tokens, device
serial numbers or configuration files in issues, logs or pull requests.
