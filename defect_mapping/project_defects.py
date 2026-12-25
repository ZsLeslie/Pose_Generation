"""Project a defect cloud onto annotated left or right images."""

if __package__:
    from .mapper.projection import main, parse_args, run
else:
    from mapper.projection import main, parse_args, run


if __name__ == "__main__":
    main()
