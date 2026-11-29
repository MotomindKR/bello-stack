# Motor control and recovery

## Sub-features

Discovery, lease ownership, command streaming, stale feedback, recovery, watchdog damping and shutdown.

## How to get to it (user POV)

Connect a Rust or Python client to hardwared. Acquire the group, enable it, and start a stream of commands.

## Driving it with verify-bello

Run `nix develop --command .agents/skills/verify-bello/verify control`. The scenario suspends the emulator while commands continue, observes a stale-feedback fault, restores feedback, recovers and starts control again. Subsequent phases stop commands and expire a lease. Look for both damping causes in the transcript.

## Gotchas

Restoring feedback alone leaves the group faulted. The operator must explicitly recover it before starting again.
