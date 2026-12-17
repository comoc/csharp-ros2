// Port of swift-ros2 Tests/SwiftROS2WireTests/EntityGidTests.swift
// The entity GID rmw_zenoh_cpp derives from a liveliness token.

using System.Linq;
using CSharpROS2.Wire;
using Xunit;

namespace CSharpROS2.Tests.Wire
{
    public class EntityGidTests
    {
        /// XXH3 128-bit (default secret, seed 0) of `(i * 7 + 3) % 256` for `i` in `0..<length`, from the
        /// Python `xxhash` 3.5.0 package. The lengths cover every branch.
        [Fact]
        public void XXH3MatchesTheReferenceImplementation()
        {
            var vectors = new (int Length, ulong Low64, ulong High64)[]
            {
                (0, 0x6001_c324_468d_497fUL, 0x99aa_06d3_0147_98d8UL),
                (1, 0x13e6_08bc_156d_efedUL, 0x22bb_b76b_211a_39baUL),
                (2, 0x1c90_74b9_3943_b86cUL, 0xa6b9_dd53_b144_8722UL),
                (3, 0xa908_8dda_485b_481cUL, 0xce31_763c_bf82_45a5UL),
                (4, 0x788a_6091_54b0_fe20UL, 0x4719_7970_5907_46b1UL),
                (7, 0x7af1_e487_627d_d4bcUL, 0xa051_eefb_8df8_740eUL),
                (8, 0x3cd0_24e3_d63a_1588UL, 0xe3bc_8a5f_4617_1555UL),
                (9, 0xeafa_b1c7_f123_109fUL, 0xc72c_8824_7a9a_56d7UL),
                (15, 0xc30b_2971_5d72_82a3UL, 0x68f7_5783_c1d1_a650UL),
                (16, 0x60d7_5c5e_47d4_0a24UL, 0xce0b_9647_ab24_f884UL),
                (17, 0xeeed_7654_312a_26d7UL, 0xbfd3_27ed_cc2f_bd12UL),
                (31, 0x262d_eca0_4334_1a5bUL, 0x670e_e2d7_9d25_52f8UL),
                (32, 0xd761_fd22_e8ad_5262UL, 0x4f13_0f27_ab6b_af45UL),
                (33, 0x4193_c535_612a_c940UL, 0xd15b_2729_93d9_830fUL),
                (64, 0xaa54_9d72_c69c_d267UL, 0xfed9_53fe_6a8b_2b63UL),
                (65, 0x4362_2ea0_1271_a860UL, 0x9f55_8090_3f79_bec3UL),
                (96, 0x0ab6_3bcf_bc90_7abbUL, 0x2a35_0495_986d_b37aUL),
                (97, 0x8d17_d1af_ec22_619eUL, 0x3ffe_2e0f_781d_623cUL),
                (128, 0xc580_008b_6c92_ac53UL, 0x1b19_62a0_96ba_c78bUL),
                (129, 0xbd91_ce7a_ce4d_385bUL, 0x293e_4968_c461_9023UL),
                (160, 0x0e29_8e02_860a_8fd0UL, 0xd715_19a3_7cb7_5ab6UL),
                (192, 0x4ed9_9876_4c52_1facUL, 0x5b00_3778_4bee_7fc6UL),
                (200, 0x3801_42cd_d584_3bbdUL, 0x3220_0a52_a918_beafUL),
                (239, 0x49fb_6a0a_5210_e031UL, 0xcb7a_8da5_7ad8_3292UL),
                (240, 0x04e0_b5f0_34be_e80bUL, 0xad46_c102_1b07_6bc7UL),
                (241, 0x8bea_dd3a_8874_fe17UL, 0xac6c_3492_c3d6_b45dUL),
                (500, 0xb8bc_3e56_83ce_226aUL, 0xd4d7_627f_9740_1d3dUL),
                (1024, 0x9b81_661c_641c_72b1UL, 0x18bc_0eac_a9a3_3636UL),
                (1025, 0x806c_2072_ed71_3576UL, 0xbf44_7251_cfa9_8d7cUL),
                (2049, 0x55ae_d42c_9f15_54b6UL, 0xfc9d_a734_0154_dc6cUL),
            };
            foreach (var v in vectors)
            {
                var input = Enumerable.Range(0, v.Length).Select(i => (byte)((i * 7 + 3) % 256)).ToArray();
                var h = XXH3.Hash128Of(input);
                Assert.True(h.Low64 == v.Low64 && h.High64 == v.High64,
                    $"length {v.Length}: got {h.Low64:x16} {h.High64:x16}");
            }
        }

        /// The publisher of an rclpy node on Lyrical (rmw_zenoh_cpp 0.10.6): its token and the GID
        /// `ros2 topic info -v /e2e_s3/chatter` showed.
        [Fact]
        public void GidMatchesTheGidRmwZenohShowsForItsToken()
        {
            var token =
                "@ros2_lv/123/9aa0e28b80becd1ebd89d9110038ec5f/0/10/MP/%/%e2e_s3/ref_node/%e2e_s3%chatter/"
                + "std_msgs::msg::dds_::String_/RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18/"
                + "::,10:,:,:,,";
            Assert.Equal(
                new byte[] { 0x30, 0x58, 0xd2, 0x30, 0x8d, 0x3d, 0xd3, 0x79, 0xa2, 0xb6, 0x22, 0x9c, 0x03, 0xba, 0xbc, 0xdb },
                ZenohWireCodec.EntityGid(token));
        }
    }
}
