import multiprocessing
import sys

if __name__ == "__main__":
    multiprocessing.freeze_support()   # a frozen app must not re-run itself as a worker
    from desktop.app import main
    sys.exit(main())
