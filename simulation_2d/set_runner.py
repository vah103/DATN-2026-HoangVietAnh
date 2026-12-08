"""Command-line entry point for the fixed SET method."""
from .mapex_runner import main
from .set_policy import SETPolicy

if __name__ == "__main__":
    main(policy_factory=SETPolicy, method_name="SET")
