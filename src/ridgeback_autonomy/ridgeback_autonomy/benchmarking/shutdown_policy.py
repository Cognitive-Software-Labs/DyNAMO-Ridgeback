"""Coordinated fixed shutdown allowances for benchmark configurations."""

from dataclasses import dataclass


@dataclass(frozen=True)
class ShutdownPolicy:
    cleanup_timeout_sec: float
    call_timeout_sec: float
    runner_grace_sec: float
    configuration_grace_sec: float


_POLICIES = {
    'gz': ShutdownPolicy(4.0, 2.0, 5.0, 20.0),
    # Lab-background removal takes about 20 s in the retained Isaac run.
    # Keep room for slower replies, finalization, and launch's final SIGKILL.
    'isaac': ShutdownPolicy(60.0, 10.0, 70.0, 80.0),
}


def shutdown_policy(backend: str) -> ShutdownPolicy:
    try:
        return _POLICIES[backend]
    except KeyError as exc:
        raise ValueError(f'Unsupported benchmark shutdown backend: {backend}') from exc
