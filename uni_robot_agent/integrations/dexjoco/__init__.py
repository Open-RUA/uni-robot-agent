"""DexJoCo sessions with shared direct and hybrid tools."""

from uni_robot_agent.integrations.base import IntegrationSpec
from uni_robot_agent.integrations.hybrid import (
    HybridOptions,
    add_hybrid_cli_args,
    validate_hybrid_cli,
)


class DexjocoOptions(HybridOptions):
    run_id: str | None = None
    task: str | None = None
    seed: int | None = None


def add_cli_args(parser):
    group = parser.add_argument_group("DexJoCo episode identity")
    group.add_argument("--run-id", help="Optional expected prepared episode identity")
    group.add_argument("--task", help="Optional expected DexJoCo task name")
    group.add_argument("--seed", type=int, help="Optional expected native constructor seed")
    add_hybrid_cli_args(parser)


def validate_cli(args):
    validate_hybrid_cli(args)
    if args.action_model_binding not in (None, "dexjoco_tcp_hand"):
        raise ValueError("DexJoCo supports the dexjoco_tcp_hand binding")
    if args.sam3_url:
        raise ValueError("This DexJoCo profile provides RGB observations without SAM3 localization")


def get_integration_spec():
    from uni_robot_agent.integrations.dexhand import DIRECT_TOOLS
    from uni_robot_agent.integrations.episode_tools import EPISODE_MODULE, SCENE_MODULE, SKILLS_MODULE
    from uni_robot_agent.integrations.hybrid import HYBRID_MODULE

    from . import prompt  # noqa: F401 - register the integration prompt.
    from .session import create_session
    return IntegrationSpec(name="dexjoco", create_session=create_session,
        add_cli_args=add_cli_args, validate_cli=validate_cli, config_model=DexjocoOptions,
        tool_profiles={
            "direct": DIRECT_TOOLS,
            "hybrid": (SKILLS_MODULE, SCENE_MODULE, HYBRID_MODULE, EPISODE_MODULE),
        },
        default_tool_profile="hybrid",
        deployment_module="uni_robot_agent.integrations.dexjoco.deployment", allow_automatic_retry=False)
