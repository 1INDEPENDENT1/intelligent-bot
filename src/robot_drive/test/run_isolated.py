"""Run a native drive test in its own ROS domain and Gazebo partition."""
import os
import sys
from uuid import uuid4

import ament_cmake_test
from domain_coordinator import domain_id


if __name__ == "__main__":
    with domain_id() as domain:
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        os.environ["GZ_PARTITION"] = f"track-drive-test-{uuid4().hex}"
        sys.exit(ament_cmake_test.main())
