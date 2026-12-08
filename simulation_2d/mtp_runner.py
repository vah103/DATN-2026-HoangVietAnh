"""Command-line entry point for the fixed MTP method."""
from .mapex_runner import main
from .mtp_policy import MTPPolicy

if __name__ == "__main__":
    main(policy_factory=MTPPolicy, method_name="MTP")
