# 组件源文件目录
# set(src_dirs
#     LED)

# # 组件的头文件目录
# set(include_dirs
#     LED) 

# # 组件依赖的其他组件   
# set(requires
#     driver)

# # 注册组件
# idf_component_register(SRC_DIRS ${src_dirs} INCLUDE_DIRS ${include_dirs} REQUIRES ${requires})

# # 添加编译选项
# #components_compile_options(-ffast-math -O3 -Wno-error=format=-Wno-format)
# component_compile_options(-ffast-math -O3 -Wno-error=format)

# BSP组件注册
idf_component_register(
    SRCS "bsp_DHT11.c" "bsp_battery.c"
    INCLUDE_DIRS "."
    REQUIRES driver freertos nvs_flash
)
