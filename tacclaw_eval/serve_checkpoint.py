"""Child entry point, executed under the selected OpenPI environment."""

import argparse
import logging
from collections.abc import Mapping
from pathlib import Path


def serve(checkpoint, train_config, port, expected_identity, launch_token):
    from openpi.policies import policy_config
    from openpi.serving import websocket_policy_server
    from openpi.training import config

    training = config.get_config(train_config)
    metadata = training.policy_metadata
    if not isinstance(metadata, Mapping) or metadata.get("tacclaw_eval") != expected_identity:
        raise ValueError(
            "OpenPI training config policy_metadata['tacclaw_eval'] does not match the selected checkpoint manifest"
        )
    policy = policy_config.create_trained_policy(training, checkpoint)
    server = websocket_policy_server.WebsocketPolicyServer(
        policy=policy, host="127.0.0.1", port=port,
        metadata={**metadata, "tacclaw_eval_launch_token": launch_token},
    )
    server.serve_forever()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--train-config", required=True)
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--model-id", required=True)
    parser.add_argument("--preprocess-version", required=True)
    parser.add_argument("--contract-sha256", required=True)
    parser.add_argument("--launch-token", required=True)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO)
    serve(
        args.checkpoint, args.train_config, args.port,
        {
            "model_id": args.model_id,
            "preprocess_version": args.preprocess_version,
            "contract_sha256": args.contract_sha256,
        },
        args.launch_token,
    )


if __name__ == "__main__":
    main()
