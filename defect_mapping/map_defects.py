"""Single-image CLI for front, left and right camera annotations."""

if __package__:
    from .mapper.single import main
else:
    from mapper.single import main


if __name__ == "__main__":
    main()
