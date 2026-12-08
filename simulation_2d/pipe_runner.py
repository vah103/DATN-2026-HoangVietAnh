"""Command-line entry point for PIPE on KTH."""

if __name__ == "__main__":
    from .mapex_runner import main
    from methods.pipe.parallel import ParallelScorer

    with ParallelScorer() as scorer:
        main(method_name="PIPE", pathwise_scorer=scorer)
