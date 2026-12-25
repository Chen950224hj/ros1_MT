pipeline {
    agent any

    stages {
        stage('Check source') {
            steps {
                sh 'git submodule update --init --recursive'
                sh 'test -f src/bringup/package.xml'
            }
        }

        stage('Build catkin_make') {
            steps {
                sh '''
                bash -c '
                sudo rm -rf devel/ build/
                mkdir -p devel/include
                sudo cp -a /mnt/hgfs/Share/vehicle_plan/vehicle_plan devel/include/
                source /opt/ros/noetic/setup.bash
                cd /home/puppy/MT_ws
                catkin_make
                '
                '''
            }
        }

        // stage('Run rostest') {
        //     steps {
        //         timeout(time: 10, unit: 'MINUTES') {
        //             sh '''
        //                 docker run --rm --shm-size=1g tortoisebot-ros-test \
        //                   bash -lc 'source /simulation_ws/devel/setup.bash && rostest tortoisebot_gazebo test_tortoisebot_waypoints.launch'
        //             '''
        //         }
        //     }
        // }
    }
}