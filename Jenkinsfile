pipeline {
    agent any

    stages {
        stage('Delete old') {
            steps {
                sh '''#!/bin/bash
                cd /home/puppy/MT_ws
                rm -rf src/
                '''
            }
        }

        stage('Environment Check') {
            steps {
                sh '''#!/bin/bash
                set -eo pipefail

                source /opt/ros/noetic/setup.bash

                cat /etc/os-release
                rosversion -d
                gcc --version
                g++ --version
                cmake --version
                python3 --version

                command -v catkin_make

                nproc
                free -h
                df -h .

                test "$ROS_DISTRO" = "noetic"
                '''
            }
        }

        stage('Checkout') {
            steps {
                deleteDir()
                checkout scm
                sh '''#!/bin/bash
                git submodule update --init --recursive
                git rev-parse HEAD
                // git submodule status --recursive
                test -f src/bringup/package.xml
                test -f src/decision/package.xml

                '''
            }
        }

        // stage('Dependency Check') {
        //     steps {
        //         sh '''#!/bin/bash
        //         set -eo pipefail

        //         sudo cp -a  src/ /home/puppy/MT_ws
        //         cd /home/puppy/MT_ws
        //         source /opt/ros/noetic/setup.bash
        //         sudo rosdep init
        //         rosdep update
        //         rosdep check --from-paths src --ignore-src
        //         '''
        //     }
        // }

        stage('Code Style') {
            steps {
                catchError(buildResult: 'UNSTABLE', stageResult: 'UNSTABLE') {
                    sh '''#!/bin/bash
                        set -eo pipefail

                        echo "========== Code Style Check =========="

                        mkdir -p reports

                        git ls-files -z '*.cpp' '*.hpp' '*.h' |
                            xargs -0 -r clang-format --dry-run --Werror \
                            2> reports/clang-format.log
                    '''
                }

                sh '''
                    echo "========== Code Style Summary =========="

                    if [ -f reports/clang-format.log ]; then
                        echo "格式违规数量："
                        grep -c 'clang-format-violations' reports/clang-format.log || true

                        echo "前20行检查结果："
                        head -n 20 reports/clang-format.log
                    fi
                '''
            }
        }

        stage('Static Analysis') {
            steps {
                sh '''#!/bin/bash
                    set -eo pipefail

                    echo "========== Check Cppcheck =========="

                    cppcheck --version
                    mkdir -p reports
                '''

                catchError(buildResult: 'UNSTABLE', stageResult: 'UNSTABLE') {
                    sh '''#!/bin/bash
                        set -eo pipefail

                        echo "========== Static Analysis =========="

                        cppcheck \
                            --enable=warning,performance,portability \
                            --error-exitcode=1 \
                            --xml \
                            --xml-version=2 \
                            src 2> reports/cppcheck.xml
                    '''
                }

                sh '''
                    echo "========== Cppcheck Summary =========="

                    echo "Error:"
                    grep -c 'severity="error"' reports/cppcheck.xml || true

                    echo "Warning:"
                    grep -c 'severity="warning"' reports/cppcheck.xml || true

                    echo "Performance:"
                    grep -c 'severity="performance"' reports/cppcheck.xml || true

                    echo "Portability:"
                    grep -c 'severity="portability"' reports/cppcheck.xml || true

                    echo "========== Analysis Finished =========="
                '''
            }
        }

        stage('Build Release') {
            steps {
                timeout(time: 10, unit: 'MINUTES') {
                    sh '''#!/bin/bash
                    set -eo pipefail
                    sudo cp -a  src/ /home/puppy/MT_ws
                    sudo chmod -R 777 src/
                    ls -l 
                    cd /home/puppy/MT_ws
                    sudo rm -rf devel/ build/ src/
                    mkdir -p devel/include
                    sudo cp -a /mnt/hgfs/Share/vehicle_plan/vehicle_plan devel/include/
                    cd "$WORKSPACE"
                    sudo cp -a  src/ /home/puppy/MT_ws
                    cd /home/puppy/MT_ws
                    mkdir -p reports
                    source /opt/ros/noetic/setup.bash
                    catkin_make -j4 \
                        -DCMAKE_BUILD_TYPE=Release \
                        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
                        -DCATKIN_ENABLE_TESTING=ON \
                        2>&1 | tee reports/build.log
                    '''
                }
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

    post {
        always {
            archiveArtifacts(
                artifacts: 'reports/**',
                allowEmptyArchive: true
            )
        }

        success {
            echo 'CI 构建成功'
        }

        failure {
            echo 'CI 构建失败'
        }

        unstable {
            echo 'CI 存在未通过的质量检查'
        }

        aborted {
            echo 'CI 构建被终止'
        }

        cleanup {
            deleteDir()
        }
    }
}