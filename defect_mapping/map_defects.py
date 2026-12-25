"""Batch CLI for left, right and front camera annotations."""

if __package__:
    from .mapper.batch import main, parse_args, run
else:
    from mapper.batch import main, parse_args, run


if __name__ == "__main__":
    main()
