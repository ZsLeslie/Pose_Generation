"""Batch CLI for left and right camera annotations."""

if __package__:
    from .mapper.batch import main
else:
    from mapper.batch import main


if __name__ == "__main__":
    main()
