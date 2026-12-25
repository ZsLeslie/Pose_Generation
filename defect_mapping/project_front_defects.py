"""Project a world-space defect PLY onto original or undistorted front images."""

if __package__:
    from .mapper.front_projection import main, parse_args, run
else:
    from mapper.front_projection import main, parse_args, run


if __name__ == "__main__":
    main()
