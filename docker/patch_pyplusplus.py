#!/usr/bin/env python3
"""Shorten Py++ class aliases and file names that exceed the file-name limit.

The Boost.Graph types of the PTO planner (ompl::geometric::Partial::Graph) give
value-traits aliases of several hundred characters, and Py++ 1.8.5 then fails
with "OSError: [Errno 36] File name too long" while writing
bindings/geometric/_adjacency_list_<...>__value_traits.pypp.hpp. The same
method builds the name for writing the header and for including it, so
replacing a long alias by a prefix plus a hash keeps both consistent. The
classes themselves (e.g. std::vector<Partial::Graph>) are also written to files
named after their alias (split_class_impl); there only the file, header-guard and
register-function names are shortened the same way, the Python name is kept.
"""
import importlib.util
import pathlib

OLD = '''    def create_value_traits_header_name( self, value_class ):
        return "_" + value_class.alias + "__value_traits" + self.HEADER_EXT
'''
NEW = '''    def create_value_traits_header_name( self, value_class ):
        alias = value_class.alias
        if len( alias ) > 120:
            import hashlib
            alias = alias[:80] + "_" + hashlib.sha256( alias.encode() ).hexdigest()[:32]
        return "_" + alias + "__value_traits" + self.HEADER_EXT
'''

OLD_B = """    def split_class_impl( self, class_creator):
        function_name = 'register_%s_class' % class_creator.alias
        file_path = os.path.join( self.directory_path, class_creator.alias )
        # Write the .h file...
        header_name = file_path + self.HEADER_EXT
        self.write_file( header_name
                         , self.create_header( class_creator.alias
                                               , self.create_function_code( function_name ) ) )

        # Write the .cpp file...
        cpp_code = self.create_source( class_creator.alias, function_name, [class_creator] )
"""
NEW_B = """    def split_class_impl( self, class_creator):
        alias = class_creator.alias
        if len( alias ) > 120:
            import hashlib
            alias = alias[:80] + "_" + hashlib.sha256( alias.encode() ).hexdigest()[:32]
        function_name = 'register_%s_class' % alias
        file_path = os.path.join( self.directory_path, alias )
        # Write the .h file...
        header_name = file_path + self.HEADER_EXT
        self.write_file( header_name
                         , self.create_header( alias
                                               , self.create_function_code( function_name ) ) )

        # Write the .cpp file...
        cpp_code = self.create_source( alias, function_name, [class_creator] )
"""

ROOT = pathlib.Path(importlib.util.find_spec("pyplusplus").origin).parent


def patch(rel, old, new):
    path = ROOT / rel
    src = path.read_text()
    if new not in src:
        if src.count(old) != 1:
            raise SystemExit(f"pyplusplus: anchor not found in {rel}, patch not applied")
        path.write_text(src.replace(old, new))
    print("patched", path)


patch("file_writers/multiple_files.py", OLD, NEW)
patch("file_writers/multiple_files.py", OLD_B, NEW_B)
