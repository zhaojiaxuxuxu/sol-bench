from setuptools import setup
setup(name='sol_bench', version='0.1.0', packages=['sol_bench'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/sol_bench']),
                  ('share/sol_bench', ['package.xml','使用说明.md','相位助力.md','hardware.example.ini'])],
      install_requires=['setuptools'], zip_safe=False,
      entry_points={'console_scripts': ['sol_bench = sol_bench.tracking_gui:main',
                                        'phase_assist = sol_bench.assist_gui:main']})
