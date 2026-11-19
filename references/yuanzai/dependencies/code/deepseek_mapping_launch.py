"""Derive a mapping launch from the installed factory sources without editing them."""
import ast
from pathlib import Path


class MappingLaunch(ast.NodeTransformer):
    def __init__(self,output):self.output=Path(output);self.removed_tf=0;self.removed_map=0
    def visit_Expr(self,node):
        if (isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Attribute)
                and node.value.func.attr=='add_action' and node.value.args
                and isinstance(node.value.args[0],ast.Name) and node.value.args[0].id=='map_to_odom_tf_node'):
            self.removed_tf+=1;return None
        return self.generic_visit(node)
    def visit_List(self,node):
        self.generic_visit(node)
        keep=[]
        for item in node.elts:
            if isinstance(item,ast.Call) and isinstance(item.func,ast.Name) and item.func.id in ('Node','ComposableNode'):
                if any(k.arg=='package' and isinstance(k.value,ast.Constant) and k.value.value=='nav2_map_server' for k in item.keywords):
                    self.removed_map+=1;continue
            if isinstance(item,ast.Constant) and item.value=='map_server':continue
            keep.append(item)
        node.elts=keep;return node
    def visit_Call(self,node):
        self.generic_visit(node)
        if isinstance(node.func,ast.Name) and node.func.id=='PythonLaunchDescriptionSource':
            names=[n.value for n in ast.walk(node) if isinstance(n,ast.Constant) and isinstance(n.value,str)]
            for name in ('bringup_launch.py','navigation_launch.py'):
                if any(v.endswith(name) for v in names):node.args=[ast.Constant(str(self.output/name))]
        return node


def prepare_mapping_launch(factory_dir,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    removed_tf=removed_map=0
    for name in ('t1_real_wheel_navigation.launch.py','bringup_launch.py','navigation_launch.py'):
        tree=ast.parse((Path(factory_dir)/name).read_text(encoding='utf-8'))
        adapter=MappingLaunch(output);tree=ast.fix_missing_locations(adapter.visit(tree))
        compile(tree,name,'exec')
        removed_tf+=adapter.removed_tf;removed_map+=adapter.removed_map
        (output/name).write_text(ast.unparse(tree)+'\n',encoding='utf-8')
    if removed_tf!=1 or removed_map!=2:raise ValueError('原厂导航启动结构发生变化，未切换建图导航')
    return output/'t1_real_wheel_navigation.launch.py'
