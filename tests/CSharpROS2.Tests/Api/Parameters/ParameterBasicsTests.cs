// Port of swift-ros2 Tests/SwiftROS2Tests/Parameters/ParameterStoreTests.swift, ROS2NodeOptionsTests.swift,
// ROS2ParameterConvertibleTests.swift, ROS2ParameterResultsTests.swift and ROS2ParameterTypeTests.swift.

using System;
using System.Collections.Generic;
using System.Linq;
using Xunit;

namespace CSharpROS2.Tests.Api.Parameters
{
    public class ParameterStoreTests
    {
        private static Ros2ParameterDescriptor D(string name, Ros2ParameterType type, bool readOnly = false,
            bool dynamicTyping = false, ClosedRange<long>? integerRange = null, ClosedRange<double>? floatingPointRange = null) =>
            new Ros2ParameterDescriptor(name, type, readOnly: readOnly, dynamicTyping: dynamicTyping,
                integerRange: integerRange, floatingPointRange: floatingPointRange);

        [Fact]
        public void DeclareThenHas()
        {
            var store = new ParameterStore();
            var stored = store.Declare("rate", Ros2ParameterValue.Integer(30), D("rate", Ros2ParameterType.Integer));
            Assert.Equal(Ros2ParameterValue.Integer(30), stored);
            Assert.True(store.Has("rate"));
            Assert.False(store.Has("fps"));
        }

        [Fact]
        public void DeclareTwiceThrows()
        {
            var store = new ParameterStore();
            store.Declare("rate", Ros2ParameterValue.Integer(30), D("rate", Ros2ParameterType.Integer));
            var e = Assert.Throws<Ros2ParameterException>(() =>
                store.Declare("rate", Ros2ParameterValue.Integer(40), D("rate", Ros2ParameterType.Integer)));
            Assert.Equal(Ros2ParameterException.AlreadyDeclared("rate"), e);
        }

        [Fact]
        public void UndeclareRemoves()
        {
            var store = new ParameterStore();
            store.Declare("rate", Ros2ParameterValue.Integer(30), D("rate", Ros2ParameterType.Integer));
            store.Undeclare("rate");
            Assert.False(store.Has("rate"));
        }

        [Fact]
        public void UndeclareUnknownThrows()
        {
            var store = new ParameterStore();
            var e = Assert.Throws<Ros2ParameterException>(() => store.Undeclare("rate"));
            Assert.Equal(Ros2ParameterException.NotDeclared("rate"), e);
        }

        [Fact]
        public void GetReturnsValue()
        {
            var store = new ParameterStore();
            store.Declare("rate", Ros2ParameterValue.Integer(30), D("rate", Ros2ParameterType.Integer));
            Assert.Equal(new Ros2Parameter("rate", Ros2ParameterValue.Integer(30)), store.Get("rate"));
        }

        [Fact]
        public void GetUnknownThrows()
        {
            var store = new ParameterStore();
            var e = Assert.Throws<Ros2ParameterException>(() => store.Get("rate"));
            Assert.Equal(Ros2ParameterException.NotDeclared("rate"), e);
        }

        [Fact]
        public void DescribeReturnsDescriptor()
        {
            var store = new ParameterStore();
            var d = D("rate", Ros2ParameterType.Integer, integerRange: new ClosedRange<long>(1, 120));
            store.Declare("rate", Ros2ParameterValue.Integer(30), d);
            Assert.Equal(d, store.Describe("rate"));
        }

        private static ParameterStore Populated()
        {
            var s = new ParameterStore();
            var d = new Ros2ParameterDescriptor();
            s.Declare("a", Ros2ParameterValue.Integer(1), d);
            s.Declare("b.c", Ros2ParameterValue.Integer(2), d);
            s.Declare("b.d.e", Ros2ParameterValue.Integer(3), d);
            return s;
        }

        [Fact]
        public void ListAllNoPrefix() =>
            Assert.Equal(new HashSet<string> { "a", "b.c", "b.d.e" }, Populated().List(Array.Empty<string>(), 0).Names.ToHashSet());

        [Fact]
        public void ListByPrefix() =>
            Assert.Equal(new HashSet<string> { "b.c", "b.d.e" }, Populated().List(new[] { "b" }, 0).Names.ToHashSet());

        /// <summary>depth 1: no further '.' separators after the prefix, so "b.c" matches but "b.d.e" does not.</summary>
        [Fact]
        public void ListByPrefixWithDepth() =>
            Assert.Equal(new HashSet<string> { "b.c" }, Populated().List(new[] { "b" }, 1).Names.ToHashSet());

        [Fact]
        public void SetExistingValue()
        {
            var store = new ParameterStore();
            store.Declare("rate", Ros2ParameterValue.Integer(30), D("rate", Ros2ParameterType.Integer));
            var r = store.Set(new Ros2Parameter("rate", Ros2ParameterValue.Integer(60)));
            Assert.True(r.Successful);
            Assert.Equal(Ros2ParameterValue.Integer(60), store.Get("rate").Value);
        }

        [Fact]
        public void SetUnknownFails()
        {
            var store = new ParameterStore();
            var r = store.Set(new Ros2Parameter("rate", Ros2ParameterValue.Integer(30)));
            Assert.False(r.Successful);
            Assert.Contains("rate", r.Reason);
        }

        [Fact]
        public void SetReadOnlyFails()
        {
            var store = new ParameterStore();
            store.Declare("k", Ros2ParameterValue.String("v"), D("k", Ros2ParameterType.String, readOnly: true));
            var r = store.Set(new Ros2Parameter("k", Ros2ParameterValue.String("w")));
            Assert.False(r.Successful);
            Assert.Contains("read", r.Reason);
        }

        [Fact]
        public void SetWrongTypeFailsWhenNotDynamic()
        {
            var store = new ParameterStore();
            store.Declare("rate", Ros2ParameterValue.Integer(30), D("rate", Ros2ParameterType.Integer));
            Assert.False(store.Set(new Ros2Parameter("rate", Ros2ParameterValue.String("nope"))).Successful);
        }

        [Fact]
        public void SetWrongTypeAllowedWhenDynamic()
        {
            var store = new ParameterStore();
            store.Declare("k", Ros2ParameterValue.Integer(0), D("k", Ros2ParameterType.Integer, dynamicTyping: true));
            Assert.True(store.Set(new Ros2Parameter("k", Ros2ParameterValue.String("hi"))).Successful);
        }

        [Fact]
        public void SetIntegerOutOfRange()
        {
            var store = new ParameterStore();
            store.Declare("rate", Ros2ParameterValue.Integer(30),
                D("rate", Ros2ParameterType.Integer, integerRange: new ClosedRange<long>(1, 120)));
            var r = store.Set(new Ros2Parameter("rate", Ros2ParameterValue.Integer(999)));
            Assert.False(r.Successful);
            Assert.Contains("range", r.Reason);
        }

        [Fact]
        public void SetDoubleOutOfRange()
        {
            var store = new ParameterStore();
            store.Declare("g", Ros2ParameterValue.Double(0.5),
                D("g", Ros2ParameterType.Double, floatingPointRange: new ClosedRange<double>(0.0, 1.0)));
            Assert.False(store.Set(new Ros2Parameter("g", Ros2ParameterValue.Double(2.0))).Successful);
        }

        [Fact]
        public void SetManyReportsPerEntry()
        {
            var store = new ParameterStore();
            store.Declare("a", Ros2ParameterValue.Integer(0), D("a", Ros2ParameterType.Integer));
            store.Declare("b", Ros2ParameterValue.Integer(0),
                D("b", Ros2ParameterType.Integer, integerRange: new ClosedRange<long>(0, 10)));
            var rs = store.SetMany(new[]
            {
                new Ros2Parameter("a", Ros2ParameterValue.Integer(5)),
                new Ros2Parameter("b", Ros2ParameterValue.Integer(999)),
            });
            Assert.Equal(2, rs.Count);
            Assert.True(rs[0].Successful);
            Assert.False(rs[1].Successful);
            // a is applied even though b failed.
            Assert.Equal(Ros2ParameterValue.Integer(5), store.Get("a").Value);
            Assert.Equal(Ros2ParameterValue.Integer(0), store.Get("b").Value);
        }

        [Fact]
        public void SetAtomicallyRollsBack()
        {
            var store = new ParameterStore();
            store.Declare("a", Ros2ParameterValue.Integer(0), D("a", Ros2ParameterType.Integer));
            store.Declare("b", Ros2ParameterValue.Integer(0),
                D("b", Ros2ParameterType.Integer, integerRange: new ClosedRange<long>(0, 10)));
            var r = store.SetAtomically(new[]
            {
                new Ros2Parameter("a", Ros2ParameterValue.Integer(5)),
                new Ros2Parameter("b", Ros2ParameterValue.Integer(999)),
            });
            Assert.False(r.Successful);
            Assert.Equal(Ros2ParameterValue.Integer(0), store.Get("a").Value);
            Assert.Equal(Ros2ParameterValue.Integer(0), store.Get("b").Value);
        }

        // MARK: - Declare-time validation

        [Fact]
        public void DeclareRejectsTypeMismatch()
        {
            var store = new ParameterStore();
            var e = Assert.Throws<Ros2ParameterException>(() =>
                store.Declare("rate", Ros2ParameterValue.String("30"), D("rate", Ros2ParameterType.Integer)));
            Assert.Equal(Ros2ParameterErrorKind.InvalidValue, e.Kind);
        }

        [Fact]
        public void DeclareRejectsOutOfRangeDefault()
        {
            var store = new ParameterStore();
            var e = Assert.Throws<Ros2ParameterException>(() =>
                store.Declare("rate", Ros2ParameterValue.Integer(999),
                    D("rate", Ros2ParameterType.Integer, integerRange: new ClosedRange<long>(1, 120))));
            Assert.Equal(Ros2ParameterErrorKind.InvalidValue, e.Kind);
        }

        /// <summary>Declare is the one legal write to a read-only parameter.</summary>
        [Fact]
        public void DeclareAllowsReadOnlyInitialValue()
        {
            var store = new ParameterStore();
            store.Declare("k", Ros2ParameterValue.String("v"), D("k", Ros2ParameterType.String, readOnly: true));
            Assert.Equal(Ros2ParameterValue.String("v"), store.Get("k").Value);
        }

        [Fact]
        public void ListWithDepthGreaterThanIntMaxDoesNotTrap()
        {
            var store = new ParameterStore();
            store.Declare("a", Ros2ParameterValue.Integer(0), D("a", Ros2ParameterType.Integer));
            Assert.Equal(new[] { "a" }, store.List(Array.Empty<string>(), ulong.MaxValue).Names);
        }

        [Fact]
        public void EntryReturnsNilForUndeclared() => Assert.Null(new ParameterStore().Entry("missing"));

        [Fact]
        public void EntryReturnsValueAndDescriptorForDeclared()
        {
            var store = new ParameterStore();
            store.Declare("rate", Ros2ParameterValue.Integer(30), D("rate", Ros2ParameterType.Integer));
            var entry = store.Entry("rate");
            Assert.Equal(Ros2ParameterValue.Integer(30), entry?.Value);
            Assert.Equal(Ros2ParameterType.Integer, entry?.Descriptor.Type);
        }

        [Fact]
        public void MarkServicesStartedIsOneShot()
        {
            var store = new ParameterStore();
            Assert.True(store.MarkServicesStarted());
            Assert.False(store.MarkServicesStarted());
        }

        [Fact]
        public void RegisterCallbackReturnsUniqueHandle()
        {
            var store = new ParameterStore();
            var h1 = store.RegisterOnSet(_ => Ros2SetParametersResult.Success());
            var h2 = store.RegisterOnSet(_ => Ros2SetParametersResult.Success());
            Assert.NotEqual(h1, h2);
        }

        [Fact]
        public void UnregisterCallbackReturnsTrueOnce()
        {
            var store = new ParameterStore();
            var h = store.RegisterOnSet(_ => Ros2SetParametersResult.Success());
            Assert.True(store.UnregisterCallback(h));
            Assert.False(store.UnregisterCallback(h));
        }
    }

    public class Ros2NodeOptionsTests
    {
        [Fact]
        public void DefaultsAutoRegisterParameterServices() => Assert.True(new Ros2NodeOptions().StartParameterServices);

        [Fact]
        public void DefaultStaticMatchesInit() => Assert.Equal(Ros2NodeOptions.Default, new Ros2NodeOptions());

        [Fact]
        public void OptOutOfParameterServices() =>
            Assert.False(new Ros2NodeOptions(startParameterServices: false).StartParameterServices);
    }

    public class Ros2ParameterConvertibleTests
    {
        private static Ros2ParameterValue To<T>(T v) => Ros2ParameterConvertible.ToParameterValue(v);
        private static T From<T>(Ros2ParameterValue v) => Ros2ParameterConvertible.FromParameterValue<T>(v);

        [Fact]
        public void Bool()
        {
            Assert.Equal(Ros2ParameterValue.Bool(true), To(true));
            Assert.False(From<bool>(Ros2ParameterValue.Bool(false)));
        }

        [Fact]
        public void Int64()
        {
            Assert.Equal(Ros2ParameterValue.Integer(42), To(42L));
            Assert.Equal(-7L, From<long>(Ros2ParameterValue.Integer(-7)));
        }

        [Fact]
        public void IntCoercesToInt64()
        {
            Assert.Equal(Ros2ParameterValue.Integer(42), To(42));
            Assert.Equal(-7, From<int>(Ros2ParameterValue.Integer(-7)));
        }

        [Fact]
        public void Double()
        {
            Assert.Equal(Ros2ParameterValue.Double(3.14), To(3.14));
            Assert.Equal(-1.5, From<double>(Ros2ParameterValue.Double(-1.5)));
        }

        [Fact]
        public void String()
        {
            Assert.Equal(Ros2ParameterValue.String("hi"), To("hi"));
            Assert.Equal("hi", From<string>(Ros2ParameterValue.String("hi")));
        }

        [Fact]
        public void ByteArray()
        {
            Assert.Equal(Ros2ParameterValue.ByteArray(new byte[] { 1, 2, 3 }), To(new byte[] { 1, 2, 3 }));
            Assert.Equal(new byte[] { 1, 2, 3 }, From<byte[]>(Ros2ParameterValue.ByteArray(new byte[] { 1, 2, 3 })));
        }

        [Fact]
        public void BoolArray()
        {
            Assert.Equal(Ros2ParameterValue.BoolArray(new[] { true, false }), To(new[] { true, false }));
            Assert.Equal(new[] { true }, From<bool[]>(Ros2ParameterValue.BoolArray(new[] { true })));
        }

        [Fact]
        public void Int64Array()
        {
            Assert.Equal(Ros2ParameterValue.IntegerArray(new long[] { 1, 2 }), To(new long[] { 1, 2 }));
            Assert.Equal(new long[] { 3 }, From<long[]>(Ros2ParameterValue.IntegerArray(new long[] { 3 })));
        }

        [Fact]
        public void DoubleArray()
        {
            Assert.Equal(Ros2ParameterValue.DoubleArray(new[] { 1.0, 2.0 }), To(new[] { 1.0, 2.0 }));
            Assert.Equal(new[] { 3.5 }, From<double[]>(Ros2ParameterValue.DoubleArray(new[] { 3.5 })));
        }

        [Fact]
        public void StringArray()
        {
            Assert.Equal(Ros2ParameterValue.StringArray(new[] { "a", "b" }), To(new[] { "a", "b" }));
            Assert.Equal(new[] { "x" }, From<string[]>(Ros2ParameterValue.StringArray(new[] { "x" })));
        }

        [Fact]
        public void TypeMismatchThrows()
        {
            var e = Assert.Throws<Ros2ParameterException>(() => From<long>(Ros2ParameterValue.String("seven")));
            Assert.Equal(Ros2ParameterErrorKind.InvalidType, e.Kind);
            Assert.Equal(Ros2ParameterType.Integer, e.Expected);
            Assert.Equal(Ros2ParameterType.String, e.Got);
        }
    }

    public class Ros2ParameterResultsTests
    {
        [Fact]
        public void SetParametersResultDefaults()
        {
            var ok = Ros2SetParametersResult.Success();
            Assert.True(ok.Successful);
            Assert.Equal("", ok.Reason);
            var bad = Ros2SetParametersResult.Failure("out of range");
            Assert.False(bad.Successful);
            Assert.Equal("out of range", bad.Reason);
        }
    }

    public class Ros2ParameterTypeTests
    {
        [Fact]
        public void RawValuesMatchRclInterfacesConstants()
        {
            Assert.Equal(0, (byte)Ros2ParameterType.NotSet);
            Assert.Equal(1, (byte)Ros2ParameterType.Bool);
            Assert.Equal(2, (byte)Ros2ParameterType.Integer);
            Assert.Equal(3, (byte)Ros2ParameterType.Double);
            Assert.Equal(4, (byte)Ros2ParameterType.String);
            Assert.Equal(5, (byte)Ros2ParameterType.ByteArray);
            Assert.Equal(6, (byte)Ros2ParameterType.BoolArray);
            Assert.Equal(7, (byte)Ros2ParameterType.IntegerArray);
            Assert.Equal(8, (byte)Ros2ParameterType.DoubleArray);
            Assert.Equal(9, (byte)Ros2ParameterType.StringArray);
        }

        /// <summary>Swift's failable init(rawValue:) becomes Enum.IsDefined.</summary>
        [Fact]
        public void RoundTripFromRawValue()
        {
            for (byte raw = 0; raw <= 9; raw++)
            {
                Assert.True(Enum.IsDefined(typeof(Ros2ParameterType), raw), $"undefined raw {raw}");
                Assert.Equal(raw, (byte)(Ros2ParameterType)raw);
            }
            Assert.False(Enum.IsDefined(typeof(Ros2ParameterType), (byte)10));
        }
    }
}
