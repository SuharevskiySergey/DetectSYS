import unittest
from copy import deepcopy

from beholder_point_chain_chaos_pair_match import compare_suffix_pair_snapshots


class ChaosPairMatchTests(unittest.TestCase):
    def setUp(self):
        replica_world = '/Temp/UEDPIE_0_Test.Test'
        stock_world = '/Game/ThirdPerson/UEDPIE_0_Lvl_ThirdPerson.Lvl_ThirdPerson'
        transform = dict(translation_cm=[8450, 8000, 8000], rotation_xyzw=[0, 0, 0, 1], scale_xyz=[1, 1, 1])
        identity = dict(transform, translation_cm=[0, 0, 0])
        def row(path, wrapper, scale):
            return dict(component_path=path, shape_index=0, registered_shape_diagnostics='sample',
                        has_outer_transform=False, component_world=deepcopy(transform), body_world=deepcopy(transform),
                        outer_rigid_transform=deepcopy(identity), wrapper_kind=wrapper, wrapper_scale_xyz=scale,
                        outer_reported_margin_cm=0, wrapper_reported_margin_cm=0, inner_reported_margin_cm=0)

        self.replica = dict(schema_version=1, fixture_kind='suffix_section4_isolated_replica', world_path=replica_world,
                            motion_authorized=False, atomic_pair_read=False)
        self.replica['section'] = row(replica_world + ':PersistentLevel.Cylinder.Mesh', 'ScaledConvex', [.1, .1, 1])
        self.replica['section']['inner_convex_vertices_cm'] = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
        self.replica['block'] = row(replica_world + ':PersistentLevel.Cube.Mesh', 'None', [1, 1, 1])
        self.replica['block'].update(inner_box_min_cm=[-5, -5, -5], inner_box_max_cm=[5, 5, 5])
        self.stock = deepcopy(self.replica)
        self.stock.update(fixture_kind='suffix_section4_stock_pair', world_path=stock_world)
        self.section_path = stock_world + ':PersistentLevel.Section04.ContactCylinder'
        self.block_path = stock_world + ':PersistentLevel.Block.StaticMeshComponent0'
        self.stock['section']['component_path'] = self.section_path
        self.stock['block']['component_path'] = self.block_path

    def compare(self):
        return compare_suffix_pair_snapshots(self.replica, self.stock, stock_section_path=self.section_path,
                                             stock_block_path=self.block_path)

    def test_vertex_order_and_quaternion_sign_are_not_differences(self):
        self.stock['section']['inner_convex_vertices_cm'].reverse()
        self.stock['section']['body_world']['rotation_xyzw'] = [0, 0, 0, -1]
        self.assertTrue(self.compare().same_recorded_fields)

    def test_detects_small_vertex_change_without_a_tolerance(self):
        self.stock['section']['inner_convex_vertices_cm'][0][0] = 1e-15
        self.assertEqual(self.compare().differing_fields, ('section.inner_convex_vertices_cm',))

    def test_detects_changed_shape_filter_margin_and_pose(self):
        self.stock['section']['registered_shape_diagnostics'] = 'different'
        self.stock['block']['inner_reported_margin_cm'] = .5
        self.stock['block']['body_world']['translation_cm'][0] += 1
        self.assertEqual(set(self.compare().differing_fields), {'section.registered_shape_diagnostics',
                          'block.inner_reported_margin_cm', 'block.body_world'})

    def test_identity_outer_wrapper_is_not_a_direct_box(self):
        self.stock['block']['has_outer_transform'] = True
        self.assertEqual(self.compare().differing_fields, ('block.has_outer_transform',))

    def test_raw_outer_transform_is_a_separate_difference(self):
        self.stock['block']['has_outer_transform'] = True
        outer = self.stock['block']['outer_rigid_transform']
        for field, value in (('translation_cm', [1, 0, 0]), ('rotation_xyzw', [0, 0, 0, -1])):
            with self.subTest(field=field):
                original = outer[field]
                outer[field] = value
                self.assertEqual(self.compare().differing_fields,
                                 ('block.has_outer_transform', 'block.outer_rigid_transform'))
                outer[field] = original

    def test_refuses_nonrigid_or_invalid_outer_transform(self):
        self.stock['block']['has_outer_transform'] = True
        outer = self.stock['block']['outer_rigid_transform']
        for field, value in (('scale_xyz', [1, 1, 1.000001]), ('rotation_xyzw', [0, 0, 0, 2]),
                             ('translation_cm', [float('inf'), 0, 0])):
            with self.subTest(field=field):
                original = outer[field]
                outer[field] = value
                with self.assertRaises(ValueError):
                    self.compare()
                outer[field] = original

    def test_refuses_bad_flag_and_unexpected_wrapper_roles(self):
        for document, role, value in ((self.stock, 'block', 1), (self.stock, 'section', True),
                                      (self.replica, 'block', True)):
            with self.subTest(kind=document['fixture_kind'], role=role):
                document[role]['has_outer_transform'] = value
                with self.assertRaisesRegex(ValueError, 'outer wrapper'):
                    self.compare()
                document[role]['has_outer_transform'] = False

    def test_refuses_nonidentity_placeholder_without_wrapper(self):
        self.stock['block']['outer_rigid_transform']['translation_cm'][0] = 1
        with self.assertRaisesRegex(ValueError, 'serialized identity'):
            self.compare()

    def test_refuses_another_component_or_replica_as_stock(self):
        self.stock['section']['component_path'] = self.section_path + '_other'
        with self.assertRaisesRegex(ValueError, 'identities'):
            self.compare()
        self.stock = self.replica
        with self.assertRaisesRegex(ValueError, 'snapshot kind'):
            self.compare()
