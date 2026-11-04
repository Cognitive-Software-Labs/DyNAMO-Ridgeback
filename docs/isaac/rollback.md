# Isaac 6.1 remains selected; the local 6.0.1 fallback is retired

The operator retired the workstation's local `isaac_venv_6_0_1` fallback.
The environment has been removed and is no longer a local rollback target.
`isaac_venv` continues to select `isaac_venv_6_1`, and the
application requirements remain pinned to Isaac Sim `6.1.0.0`.

## Environment selection

The Isaac backend uses `isaac_venv/bin/python3` from the workspace root unless
`ISAAC_PYTHON` selects another interpreter. The perception environment is separate:
`RIDGEBACK_PERCEPTION_VENV` can override the workspace's `perception_venv`.
Neither selected environment is part of the 6.0.1 retirement.

The old instruction to retain both versioned Isaac environments no longer
applies. A future older-runtime recovery would require a newly approved setup,
a matching reviewed application revision and fresh compatibility checks.
The historical driver recovery procedure is not a currently available local
6.0.1 fallback. Retiring that environment does not authorize driver changes or
establish that older workloads are restored.

## Verification limits

No simulator or GPU qualification accompanied this retirement. Metadata,
filesystem and launch-selection checks do not certify native application behavior.

## Archived evidence

- [Local 6.0.1 fallback retirement and superseded recovery procedure](../../archive/engineering/2026-11-04-isaac-6.0.1-environment-retirement.md)
- [Isaac 6.1 migration evidence](../../archive/engineering/2026-09-13-isaac-6.1-migration.md)
